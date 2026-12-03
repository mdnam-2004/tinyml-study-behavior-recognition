#!/usr/bin/env sh
# Create a private CA and a broker certificate for the study monitor.
#
#   ./generate_certs.sh <broker-ip-or-hostname> [more names...]
#
# Example: ./generate_certs.sh 192.168.137.1 study-broker.local
# The CA certificate (certs/ca.crt) is embedded into the ESP32-S3 firmware at
# build time. Private keys stay in certs/, which is git-ignored.
set -eu

if [ $# -lt 1 ]; then
    echo "usage: $0 <broker-ip-or-hostname> [more names...]" >&2
    exit 1
fi

cd "$(dirname "$0")"
mkdir -p certs
cd certs

san=""
for name in "$@"; do
    case "$name" in
        *[!0-9.]*) san="${san}DNS:${name}," ;;
        *)         san="${san}IP:${name}," ;;
    esac
done
san="${san%,}"

openssl req -x509 -newkey rsa:2048 -sha256 -days 3650 -nodes \
    -keyout ca.key -out ca.crt -subj "/CN=Study Monitor CA"

openssl req -newkey rsa:2048 -sha256 -nodes \
    -keyout server.key -out server.csr -subj "/CN=$1"

printf "subjectAltName=%s\nextendedKeyUsage=serverAuth\n" "$san" > server.ext
openssl x509 -req -in server.csr -CA ca.crt -CAkey ca.key -CAcreateserial \
    -out server.crt -days 825 -sha256 -extfile server.ext

rm -f server.csr server.ext
chmod 600 ca.key server.key
echo "Created certs/ca.crt, certs/server.crt and certs/server.key for: $san"
