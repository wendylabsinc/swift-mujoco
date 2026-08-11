# `sim` CLI: hand-rolled parsing -> swift-argument-parser

Step 1 of the CLI/config/lifecycle refactor described in
`docs/superpowers/specs/2026-08-11-cli-config-lifecycle-design.md`.

## What changed

- **`Package.swift`**: added `swift-argument-parser`, pinned `exact: "1.7.0"`
  (matching how `mlx-swift` is pinned, for the same reproducibility reason --
  see the comment added next to the dependency). Added the `ArgumentParser`
  product to the `Sim` executable target's dependencies.
- **`Sources/sim/main.swift`**: replaced the hand-rolled `switch
  CommandLine.arguments` dispatch with a `Sim: ParsableCommand` root command
  and two real subcommands, `Sim.ListScenarios` (`sim list`) and `Sim.Run`
  (`sim run`).
  - All range/exclusivity checks (`--seeds`/`--seed` mutual exclusivity, the
    `--from`/`--to`/`--by` all-or-nothing rule, finiteness, `--by > 0`,
    `--from <= --to`) live in `Sim.Run.validate()`, not scattered through
    `run()`.
  - `resolveModelPath()` and the "no scenario named ..." check remain in
    `run()` (they need file I/O and the resolved model path first) but now
    throw `ValidationError` instead of `print` + `exit(2)`, so they go
    through the same ArgumentParser error path as everything else.
  - Numeric flags (`--seed`, `--seeds`, `--from`, `--to`, `--by`) are typed
    `UInt64?`/`Double?` options. An unparsable value is now a parse error
    raised by ArgumentParser *before* `run()` is ever called -- this is what
    closes both defects described below.
- **`Sources/SimHarnessGo2/Go2ScenarioCatalog.swift`** (new): the four
  `ScenarioDeclaration`s (`walk-then-stop`, `walk-budget-sweep`,
  `speed-sweep`, `walk-only`) moved out of `main.swift` into
  `Go2ScenarioCatalog.declarations(modelXMLPath:)`. This is exactly the kind
  of "non-trivial logic in an executable with no test target" the task
  flagged: the catalog defines what each scenario measures (axes, seed
  count, jitter, metrics), and that shape is now pinned by a test instead of
  only by running the binary.
- **`Tests/SimHarnessGo2Tests/Go2ScenarioCatalogTests.swift`** (new): 5
  tests covering the catalog's names, axes, seed ranges and episode counts
  (including the 85-episode default for `walk-then-stop` that the hard
  constraints warn against running by default).
- `ScenarioDeclaration.overriding(seeds:axis:)` in `SimHarness` is unchanged
  and is still what the CLI calls to combine overrides -- no override logic
  moved back into the executable.

### Note on scope

The design doc and task both describe three declared scenarios
(`walk-then-stop`, `walk-budget-sweep`, `walk-only`). By the time this step
started, a fourth (`speed-sweep`) already existed in `main.swift` on `main`.
It's preserved as-is in the new catalog and covered by `sim list`'s output
below; nothing about it needed to change for this refactor.

## Verification (all run against the built release binary)

Binary: `.build/arm64-apple-macosx/release/sim`, built with
`swift build -c release --product sim` after
`export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`.

### `sim list` -- every scenario with its episode count

```
$ sim list
walk-then-stop  (85 episodes)
walk-budget-sweep  (10 episodes)
speed-sweep  (7 episodes)
walk-only  (1 episodes)
```

### `--help` at root and on each subcommand

```
$ sim --help
OVERVIEW: Run declared simulation scenarios and report measured behavior.

USAGE: sim <subcommand>

OPTIONS:
  -h, --help              Show help information.

SUBCOMMANDS:
  list                    List every declared scenario and its episode count.
  run                     Run a sweep for one scenario and print its report.

  See 'sim help <subcommand>' for detailed help.
```

```
$ sim run --help
OVERVIEW: Run a sweep for one scenario and print its report.

--seeds overrides the seed count to a range of 1...n; --seed runs
exactly that one seed and is what a failed episode's reported seed
should be re-run with. The two are mutually exclusive.

--from/--to/--by override the walkSteps axis and must all be given
together -- giving only some of the three is rejected rather than
silently ignored.

Overriding seeds and overriding the axis are independent: giving
one never discards the other.

USAGE: sim run --scenario <scenario> [--seed <seed>] [--seeds <seeds>] [--from <from>] [--to <to>] [--by <by>]

OPTIONS:
  --scenario <scenario>   Name of the scenario to run (see `sim list`).
  --seed <seed>           Run exactly this one seed instead of the scenario's
                          declared seed range. Mutually exclusive with --seeds.
  --seeds <seeds>         Override the seed count to a range of 1...n. Mutually
                          exclusive with --seed.
  --from <from>           Override the walkSteps axis lower bound. Requires
                          --to and --by.
  --to <to>               Override the walkSteps axis upper bound. Requires
                          --from and --by.
  --by <by>               Override the walkSteps axis step size (must be
                          positive). Requires --from and --to.
  -h, --help              Show help information.
```

### The two original Important defects -- now rejected loudly

```
$ sim run --scenario walk-then-stop --seeds 1 --from 50
Error: --from/--to/--by must all be given together (got 1 of 3)
Usage: sim run --scenario <scenario> [--seed <seed>] [--seeds <seeds>] [--from <from>] [--to <to>] [--by <by>]
  See 'sim run --help' for more information.
EXIT=64
```

```
$ sim run --scenario walk-only --seeds notanumber
Error: The value 'notanumber' is invalid for '--seeds <seeds>'
Help:  --seeds <seeds>  Override the seed count to a range of 1...n. Mutually exclusive with --seed.
Usage: sim run --scenario <scenario> [--seed <seed>] [--seeds <seeds>] [--from <from>] [--to <to>] [--by <by>]
  See 'sim run --help' for more information.
EXIT=64
```

Previously: the first printed a full report while silently discarding
`--from`; the second exited 0 having quietly used the default seed count.
Both now fail before any scenario runs, with exit code 64.

### `--seed`/`--seeds` mutual exclusivity

```
$ sim run --scenario walk-only --seed 1 --seeds 2
Error: --seeds and --seed are mutually exclusive
EXIT=64
```

### `--from`/`--to`/`--by` validity

```
$ sim run --scenario walk-only --from 10 --to 20 --by=-2
Error: --by must be positive, got -2.0
EXIT=64

$ sim run --scenario walk-only --from 20 --to 10 --by 2
Error: --from (20.0) must not be greater than --to (10.0)
EXIT=64

$ timeout 20 sim run --scenario walk-only --from 10 --to inf --by 2
Error: --from/--to/--by must all be finite, got 10.0...inf by 2.0
EXIT=64
```

The `--to inf` case returned immediately (under the 20s timeout) rather than
hanging, confirming the finiteness guard still fires before `AxisRange.range`
is ever called.

### Unknown `--scenario`

```
$ sim run --scenario nonexistent-scenario
Error: no scenario named 'nonexistent-scenario'
EXIT=64
```

### Missing Menagerie model

Verified by temporarily editing `resolveModelPath()`'s search directories to
nonexistent paths, rebuilding, running, and reverting the edit (the real
model lives outside the worktree, under `$HOME/.cache`, and the sandbox
correctly refuses to let this agent change `$HOME` or touch files outside
the worktree, so this was the safe way to exercise the branch against the
real binary rather than only reading the code):

```
$ sim list
Error: Menagerie Go2 not found in [...].
Fetch it with:
  git clone --depth 1 --filter=blob:none --sparse \
    https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
  git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
EXIT=64
```

Same message text as before, still fails loudly, now via `ValidationError`.

### Seed/axis override independence

```
$ sim run --scenario walk-only --seeds 2
scenario: walk-only
episodes: 2
```

`walk-only` is axis-free (1 combination) x `--seeds 2` = 2 episodes, matching
"axis size x seeds" with no axis override discarding the seed override (or
vice versa).

```
$ sim run --scenario walk-then-stop --seed 1 --from 110 --to 114 --by 2
scenario: walk-then-stop
episodes: 3
```

3 walkSteps values (110, 112, 114) x 1 seed = 3, confirming the axis
override and the seed override compose independently in the other
direction too.

### Other loud-failure checks

```
$ sim                           # no subcommand -> full help, exit 0 (same as before)
$ sim bogus-subcommand          # Error: Unexpected argument 'bogus-subcommand', EXIT=64
$ sim run                       # Error: Missing expected argument '--scenario <scenario>', EXIT=64
$ sim run --scenario walk-only --bogus-flag   # Error: Unknown option '--bogus-flag', EXIT=64
```

## Test suite

```
$ swift test
Test run with 490 tests in 2 suites passed after 13.540 seconds.
```

490 = the existing 485 + the 5 new `Go2ScenarioCatalogTests`. 0 failures,
exit code 0.

## Behaviour differences from the old CLI (all acceptable per the task)

- **Exit codes changed.** The old CLI used `exit(2)` for every rejection and
  `exit(0)` for no-args. ArgumentParser uses its own conventions: validation
  failures (mutual exclusivity, the trio rule, unknown scenario, missing
  model, unparsable numeric flags) now exit **64** (`EX_USAGE`); no
  subcommand still exits **0** (prints help, same as before, by coincidence
  of ArgumentParser's own "no arguments" handling).
- **Error messages now include a `Usage:` line and a "See '... --help'"
  pointer** below the original message text. The original message content
  is preserved (e.g. the Menagerie fetch instructions are verbatim), just
  with ArgumentParser's own boilerplate appended.
- **Cosmetic-only quirk in the appended usage line**, not a functional
  regression: errors thrown from inside `validate()` (mutual exclusivity,
  the trio rule, `--by`/finite/ordering checks) get the subcommand-specific
  usage line (`Usage: sim run --scenario ...`). Errors thrown from `run()`
  itself (unknown scenario, missing model) get the *root* command's usage
  line (`Usage: sim <subcommand>`) instead, because ArgumentParser resolves
  the "type" used for that fallback usage string from the root command that
  `.main()` was called on, not the subcommand instance that actually threw.
  The error message text itself is unaffected and still clear either way;
  only the boilerplate usage hint below it differs.
- **Negative numeric values need `=` syntax**: `--by -2` is ambiguous to
  ArgumentParser's tokenizer (a bare `-2` after a space can look like a
  short option) and must be written `--by=-2`. Not exercised by any
  required behaviour (`--by` must be positive anyway), but worth knowing if
  a future flag legitimately wants a negative default.
- **`sim list` and `sim run` now resolve/validate the model before doing
  anything else, same as before** -- no change here, just confirming the
  ordering (model resolution, then scenario lookup, then override
  validation via `validate()` which runs before `run()`) still matches the
  original "fail before running anything" behaviour.

## What moved into `SimHarnessGo2` for testability

- `Go2ScenarioCatalog.declarations(modelXMLPath:)` -- the four scenario
  declarations, previously a free function (`declarations()`) inside
  `main.swift` with no way to test it. Tests now pin the scenario names,
  axes, seed ranges and episode counts directly.

`resolveModelPath()` (file search under two fixed directories, wrapper
writing, fetch-instructions message) stayed in `main.swift`: it's CLI
process glue (constructs the concrete search paths, decides what to print
and exit(2)/throw on failure) rather than sweep/scenario domain logic, and
the functions it calls (`Go2SimModel.resolveScene`/`writeWrapper`) already
live in and belong to `RobotKitSim`.
