#!/usr/bin/env bash
# Idempotent installer for doso-geo-gateway on 47.103.89.137 (geo.dosorobotics.com).
# Expects /etc/doso/robot-cloud/geo-gateway/geo-gateway.env and tokens.json to be provisioned separately.
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOMAIN="${DOSO_GEO_DOMAIN:-geo.dosorobotics.com}"
ACME_WEBROOT="${DOSO_ACME_WEBROOT:-/var/lib/doso-acme}"
CERT_EMAIL="${DOSO_CERT_EMAIL:-ops@dosorobotics.com}"

install -d -o root -g doso-cloud -m 0750 /etc/doso/robot-cloud/geo-gateway
install -o root -g root -m 0755 "${SRC_DIR}/doso_geo_gateway.py" /opt/doso/bin/doso-geo-gateway.py
install -o root -g root -m 0644 "${SRC_DIR}/doso-geo-gateway.service" /etc/systemd/system/doso-geo-gateway.service
install -o root -g root -m 0644 "${SRC_DIR}/doso-geo-zones.conf" /etc/nginx/conf.d/doso-geo-zones.conf

systemctl daemon-reload
systemctl enable doso-geo-gateway.service
systemctl restart doso-geo-gateway.service

# Wait for local listener before exposing via Nginx.
for _ in $(seq 1 20); do
    if curl -sf http://127.0.0.1:8160/health >/dev/null 2>&1; then
        break
    fi
    sleep 0.25
done
curl -sf http://127.0.0.1:8160/health >/dev/null

# Bootstrap HTTP-only ACME vhost if TLS cert does not yet exist.
if [ ! -f "/etc/letsencrypt/live/${DOMAIN}/fullchain.pem" ]; then
    cat > "/etc/nginx/sites-available/doso-geo" <<EOF
server {
    listen 80;
    listen [::]:80;
    server_name ${DOMAIN};

    location ^~ /.well-known/acme-challenge/ {
        root ${ACME_WEBROOT};
        default_type text/plain;
        try_files \$uri =404;
    }

    location / {
        return 404;
    }
}
EOF
    ln -sfn /etc/nginx/sites-available/doso-geo /etc/nginx/sites-enabled/doso-geo
    nginx -t
    systemctl reload nginx

    certbot certonly --webroot -w "${ACME_WEBROOT}" \
        -d "${DOMAIN}" \
        --non-interactive --agree-tos --email "${CERT_EMAIL}"
fi

install -o root -g root -m 0644 "${SRC_DIR}/nginx-geo.dosorobotics.com.conf" /etc/nginx/sites-available/doso-geo
ln -sfn /etc/nginx/sites-available/doso-geo /etc/nginx/sites-enabled/doso-geo
nginx -t
systemctl reload nginx

echo "Installed and verified https://${DOMAIN}"
