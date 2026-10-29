#!/usr/bin/env bash
# Self-signed certificate for the web console. HTTPS is what lets the
# browser use the microphone (getUserMedia needs a secure context).
# Covers every address the Pi answers on now; re-run if the IP changes.
set -euo pipefail
DIR="${WALLE_CONFIG_DIR:-$HOME/.walle}/certs"
mkdir -p "$DIR"
SAN="DNS:localhost,DNS:$(hostname),DNS:$(hostname).local,IP:127.0.0.1,IP:192.168.50.1"
for ip in $(hostname -I); do SAN="$SAN,IP:$ip"; done
openssl req -x509 -newkey rsa:2048 -nodes -days 3650 \
    -keyout "$DIR/key.pem" -out "$DIR/cert.pem" \
    -subj "/CN=$(hostname)" -addext "subjectAltName=$SAN" 2>/dev/null
chmod 600 "$DIR/key.pem"
echo "certificate written to $DIR (subjectAltName: $SAN)"
