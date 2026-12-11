#!/usr/bin/env bash
# Görev logunu canlı, gürültüsü süzülmüş ve renkli gösterir.
# Ham hâli: /tmp/mission.log     Kullanım: log.sh [geçmişten kaç satır]
E=$'\e'
tail -n "${1:-0}" -F /tmp/mission.log 2>/dev/null \
 | grep -a --line-buffered -vE "callback queue slow|mavsdk_server|GUI (dis)?connected|_IceTrans|Session management|XDG_SESSION_TYPE" \
 | sed -u -E \
   -e "/Command '.*accepted/s/.*/$E[1;36m&$E[0m/;t" \
   -e "/State transition/s/.*/$E[1;34m&$E[0m/;t" \
   -e "/QR CONFLICT|YANLIS|DISINDA|OKUNAMADI/s/.*/$E[1;31m&$E[0m/;t" \
   -e "/QR okuma|QR locked|QR read|QR OKUMA RAPORU|CONTINUE complete/s/.*/$E[1;32m&$E[0m/;t" \
   -e "/ERROR|CRITICAL|Traceback/s/.*/$E[1;31m&$E[0m/;t" \
   -e "/WARNING|rejected/s/.*/$E[1;33m&$E[0m/"
