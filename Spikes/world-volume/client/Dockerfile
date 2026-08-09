FROM alpine:3.20
RUN apk add --no-cache socat
CMD ["sh", "-c", "\
  echo '--- /world contents as seen by client ---'; ls -la /world; \
  echo '--- file written by the other app ---'; cat /world/server.txt || echo 'MISSING: volume is NOT shared'; \
  for i in $(seq 1 30); do \
    if [ -S /world/world.sock ]; then \
      echo ping | socat - UNIX-CONNECT:/world/world.sock && echo 'RESULT: socket-ok' && exit 0; \
      echo 'RESULT: socket present but not connectable'; exit 1; \
    fi; \
    echo \"waiting for socket ($i/30)\"; sleep 1; \
  done; \
  echo 'RESULT: socket never appeared'; exit 1"]
