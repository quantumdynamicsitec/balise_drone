#!/bin/sh
# Compile (hors du dossier du projet) et lance tous les tests sur PC. Requis : gcc, g++, python3.
# Le test pymavlink est lancé seulement si pymavlink est installé (pip install pymavlink).
cd "$(dirname "$0")/.." || exit 1
export PYTHONDONTWRITEBYTECODE=1
B="${TMPDIR:-/tmp}/lora_tests_$$"
mkdir -p "$B" || exit 1
trap 'rm -rf "$B"' EXIT
set -e
W="-Wall -Wextra -Werror"
INC="-I lib/lora_proto -I lib/mesh_core -I lib/gcs_bridge"
PROTO="lib/lora_proto/lora_proto.c"
CORE="lib/mesh_core/mesh_node.c lib/mesh_core/plan.c lib/mesh_core/hmac_sha256.c"
TUN="lib/mesh_core/tunnel_bridge.c lib/gcs_bridge/mav_codec.c"
FCD="lib/mesh_core/fc_direct.c lib/mesh_core/drop_plan.c lib/mesh_core/mission_client.c"

echo "== compilation"
gcc -std=c99 $W $INC test/test_proto.c $PROTO -o "$B/test_proto"
g++ -std=c++11 $W $INC test/test_duty.cpp -o "$B/test_duty"
gcc -std=c99 $W $INC test/test_crypto.c lib/mesh_core/hmac_sha256.c -o "$B/test_crypto"
gcc -std=c99 $W $INC test/test_plan.c lib/mesh_core/plan.c lib/mesh_core/hmac_sha256.c $PROTO -lm -o "$B/test_plan"
gcc -std=c99 $W $INC test/test_plan_line.c lib/mesh_core/plan_line.c lib/mesh_core/plan.c lib/mesh_core/hmac_sha256.c $PROTO -lm -o "$B/test_plan_line"
gcc -std=c99 $W -O2 $INC test/test_mesh_sim.c $CORE $PROTO -o "$B/test_mesh_sim"
gcc -std=c99 $W -O2 -I test $INC test/test_tunnel.c $CORE $TUN $PROTO -lm -o "$B/test_tunnel"
gcc -std=c99 $W -O2 -I test $INC test/test_fc_direct.c $CORE $TUN $FCD $PROTO -lm -o "$B/test_fc_direct"
gcc -std=c99 $W -O2 -I test $INC test/tunnel_stdio.c $CORE $TUN $PROTO -lm -o "$B/tunnel_stdio"
gcc -std=c99 $W -D_POSIX_C_SOURCE=200809L $INC test/mav_stdio.c lib/gcs_bridge/mav_server.c lib/gcs_bridge/mav_codec.c \
    lib/mesh_core/plan.c lib/mesh_core/hmac_sha256.c $PROTO -lm -o "$B/mav_stdio"

gcc -std=c99 $W $INC test/drop_stdio.c lib/mesh_core/drop_plan.c lib/mesh_core/mission_client.c lib/mesh_core/plan.c lib/mesh_core/hmac_sha256.c \
    $PROTO lib/gcs_bridge/mav_codec.c -lm -o "$B/drop_stdio"

echo "== tests"
"$B/test_proto"
"$B/test_duty"
"$B/test_crypto"
"$B/test_plan"
"$B/test_plan_line"
"$B/test_mesh_sim"
"$B/test_tunnel"
"$B/test_fc_direct"
python3 test/test_approach.py
if python3 -c "import pymavlink" 2>/dev/null; then
    python3 test/test_mav_pymavlink.py "$B/mav_stdio"
else
    echo "pymavlink absent : test du pont MAVLink ignoré (pip install pymavlink)"
fi
# Code Python du dépôt Cohendrone contre le pont TUNNEL : COHENDRONE_SRC=<dossier src du dépôt> (ou dépôt à côté du projet)
if python3 -c "import pymavlink" 2>/dev/null; then
    python3 test/test_tunnel_repo.py "$B/tunnel_stdio" ${COHENDRONE_SRC:+"$COHENDRONE_SRC"}
fi
# DROP_PLAN et envoi de mission (lot L5) contre le code Python du dépôt et pymavlink
if python3 -c "import pymavlink" 2>/dev/null; then
    python3 test/test_drop_repo.py "$B/drop_stdio" ${COHENDRONE_SRC:+"$COHENDRONE_SRC"}
fi
echo "== tout est passe"
