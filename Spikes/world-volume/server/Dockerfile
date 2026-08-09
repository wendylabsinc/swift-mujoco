FROM alpine:3.20
RUN apk add --no-cache socat
CMD ["sh", "-c", "\
  rm -f /world/world.sock && \
  echo server-was-here > /world/server.txt && \
  echo 'server: listening on /world/world.sock' && \
  socat UNIX-LISTEN:/world/world.sock,fork SYSTEM:'echo pong-from-server'"]
