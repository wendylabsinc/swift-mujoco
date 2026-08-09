# go2-walk-policy-real checklist

Modeled on docs/go2-hardware-bringup-checklist.md — read that checklist's
own safety framing first if you haven't run it.

This executable commands the robot to walk autonomously using a ported
third-party policy, not a fixed stand pose — a materially different risk
than go2-hardware-bringup's single soft-start-to-standing motion. Do not
run it without every item below confirmed.

1. **Physical safety.** The robot has at least 3 meters of clear, flat,
   obstacle-free space directly in front of it (the trotting command asks
   for ~1.5 m/s forward). No people, pets, furniture, stairs, or drops
   within that space or to either side.
2. **A human is present and ready to intervene** — physically able to
   reach the robot's e-stop or power switch, not just watching a terminal.
3. **Network check**: confirm the same DDS reachability go2-hardware-bringup's
   own checklist establishes (either direct LAN or via the deployed
   go2-network-bridge, matching whichever this run actually uses).
4. **No competing controller** running against the same domain/topics
   (same requirement as go2-hardware-bringup's checklist, same reason).
5. **Run go2-observe first** (read-only) to confirm LowState is flowing
   before ever running this tool.
6. Only once 1-5 are confirmed: run
   `swift run go2-walk-policy-real --confirm-real-motion`, watch the robot
   (not just the terminal) continuously, and be ready to Ctrl-C or hit
   the physical e-stop at the first sign of instability.
7. Record the outcome (distance walked, whether it fell, anything
   unexpected) back into this plan's ledger / a follow-up note — this
   first real run is exactly the kind of result that should inform
   whether kp/kd tuning or further work is needed before treating this as
   done.
