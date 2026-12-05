#include "tunnel_bridge.h"
#include <string.h>

/* ---------- contrat des payloads (interfaces/mavlink/tunnel_payloads.md) ---------- */

size_t tunnel_payload_size(uint16_t pt)
{
    switch (pt) {
    case TUN_FIRE_TARGET:   return 34;
    case TUN_TARGET_ACK:    return 10;
    case TUN_DROP_INTENT:   return 26;
    case TUN_DROP_REPORT:   return 26;
    case TUN_PLAN_REPORT:   return 50;
    case TUN_DROP_PLAN:     return 114;
    case TUN_PLAN_DECISION: return 19;
    default:                return 0;    /* inconnu, ou retiré (32772, 32773) */
    }
}

static uint8_t sysid_of(uint8_t node)
{
    return node == LP_NODE_DETECTOR ? TUN_SYSID_SCOUT : node == LP_NODE_DROPPER ? TUN_SYSID_TANKER : TUN_SYSID_GCS;
}

int tunnel_policy_tx(uint8_t role, uint8_t mode, uint16_t pt, const uint8_t *data, size_t len, uint8_t *dst)
{
    size_t want = tunnel_payload_size(pt);
    if (!want) return TUN_ERR_TYPE;
    if (len != want) return TUN_ERR_SIZE;
    uint8_t d = 0;

    switch (pt) {
    case TUN_FIRE_TARGET:
        if (role != LP_NODE_DETECTOR) return TUN_ERR_ROLE;
        d = LP_NODE_DROPPER; break;
    case TUN_TARGET_ACK: case TUN_DROP_INTENT: case TUN_DROP_REPORT:
        if (role != LP_NODE_DROPPER) return TUN_ERR_ROLE;
        d = LP_NODE_DETECTOR; break;
    case TUN_PLAN_REPORT:
        if (role == LP_NODE_DROPPER) d = LP_NODE_DETECTOR;
        else if (role == LP_NODE_DETECTOR) d = LP_NODE_GROUND;
        else return TUN_ERR_ROLE;
        break;
    case TUN_DROP_PLAN:
        if (role != LP_NODE_DETECTOR) return TUN_ERR_ROLE;
        d = (data[18] == TUN_ETAT_PROPOSE) ? LP_NODE_GROUND : LP_NODE_DROPPER;   /* proposition au sol, ordre au cargo */
        break;
    case TUN_PLAN_DECISION:
        if (role == LP_NODE_DETECTOR) {                       /* le SCOUT ne relaie au cargo qu'une annulation */
            if (data[16] != TUN_DECISION_ANNULER) return TUN_ERR_DECISION;
            d = LP_NODE_DROPPER;
        } else if (role == LP_NODE_GROUND) {
            if (mode == MESH_MODE_AUTO) return TUN_ERR_MODE;   /* le sol n'influence pas le vol */
            if (data[16] != TUN_DECISION_VALIDER && data[16] != TUN_DECISION_ANNULER) return TUN_ERR_DECISION;
            d = LP_NODE_DETECTOR;
        } else return TUN_ERR_ROLE;
        break;
    default: return TUN_ERR_TYPE;
    }
    if (dst) *dst = d;
    return 0;
}

int tunnel_policy_rx(uint8_t role, uint8_t mode, uint8_t src, uint16_t pt, const uint8_t *data, size_t len)
{
    size_t want = tunnel_payload_size(pt);
    if (!want) return TUN_ERR_TYPE;
    if (len != want) return TUN_ERR_SIZE;

    if (role == LP_NODE_GROUND) {                              /* observation : ce que les drones ont le droit d'émettre */
        if (src != LP_NODE_DETECTOR && src != LP_NODE_DROPPER) return TUN_ERR_SOURCE;
        return tunnel_policy_tx(src, mode, pt, data, len, NULL);
    }
    if (role == LP_NODE_DROPPER) {
        if (src != LP_NODE_DETECTOR) return TUN_ERR_SOURCE;    /* le TANKER n'accepte rien d'autre que du SCOUT */
        switch (pt) {
        case TUN_FIRE_TARGET: return 0;
        case TUN_DROP_PLAN:   return data[18] == TUN_ETAT_PROPOSE ? TUN_ERR_PROPOSAL : 0;
        case TUN_PLAN_DECISION: return data[16] == TUN_DECISION_ANNULER ? 0 : TUN_ERR_DECISION;
        default: return TUN_ERR_ROLE;
        }
    }
    if (role == LP_NODE_DETECTOR) {
        if (src == LP_NODE_DROPPER) {
            switch (pt) {
            case TUN_TARGET_ACK: case TUN_DROP_INTENT: case TUN_DROP_REPORT: case TUN_PLAN_REPORT: return 0;
            default: return TUN_ERR_ROLE;
            }
        }
        if (src == LP_NODE_GROUND) {
            if (pt != TUN_PLAN_DECISION) return TUN_ERR_SOURCE;
            if (mode == MESH_MODE_AUTO) return TUN_ERR_MODE;
            return (data[16] == TUN_DECISION_VALIDER || data[16] == TUN_DECISION_ANNULER) ? 0 : TUN_ERR_DECISION;
        }
        return TUN_ERR_SOURCE;
    }
    return TUN_ERR_ROLE;
}

/* ---------- pont ---------- */

void tunnel_bridge_init(tunnel_bridge_t *b, mesh_node_t *mesh,
                        void (*uart_write)(void *, const uint8_t *, size_t), void *uctx)
{
    memset(b, 0, sizeof(*b));
    b->mesh = mesh;
    b->uart_write = uart_write;
    b->uctx = uctx;
    mav_parser_init(&b->parser);
}

static void write_tunnel(tunnel_bridge_t *b, uint8_t sysid, uint16_t pt, const uint8_t *data, uint8_t dlen)
{
    uint8_t pl[5 + LP_MAX_DATAGRAM], out[MAV_MAX_FRAME];
    memset(pl, 0, sizeof(pl));
    mav_put16(pl, pt);
    pl[2] = 0; pl[3] = 0;                       /* destinataire : diffusion, comme la copie vers le sol du contrat */
    pl[4] = dlen;
    memcpy(&pl[5], data, dlen);
    size_t n = mav_encode(MAVMSG_TUNNEL, pl, (uint8_t)sizeof(pl), b->mav_seq++, sysid, TUN_COMPID, out);
    if (n) b->uart_write(b->uctx, out, n);
}

void tunnel_bridge_uart_byte(tunnel_bridge_t *b, uint8_t c)
{
    mav_msg_t m;
    if (!mav_parse_byte(&b->parser, c, &m)) return;
    if (m.msgid != MAVMSG_TUNNEL) { b->st.uart_other++; if (b->on_fc_msg) b->on_fc_msg(b->hctx, &m); return; }

    uint16_t pt = mav_get16(m.payload);
    uint8_t plen = m.payload[4];
    if (plen > LP_MAX_DATAGRAM) { b->st.tx_refused++; b->st.last_refusal = TUN_ERR_SIZE; return; }
    const uint8_t *data = &m.payload[5];

    uint8_t dst = 0;
    int r = tunnel_policy_tx(b->mesh->id, b->mesh->mode, pt, data, plen, &dst);
    if (r != 0) { b->st.tx_refused++; b->st.last_refusal = r; return; }
    if (mesh_send_datagram(b->mesh, dst, pt, data, plen) != 0) { b->st.tx_radio_busy++; return; }
    b->st.tx_ok++;
}

void tunnel_bridge_on_datagram(tunnel_bridge_t *b, uint8_t src, uint8_t dst, uint16_t pt, const uint8_t *data, uint8_t dlen)
{
    uint8_t me = b->mesh->id;
    int mine = (dst == me || dst == LP_NODE_BCAST);
    if (me == LP_NODE_GROUND) {
        if (!b->forward_to_ground_uart || mine) return;       /* les trames destinées au sol (décisions) ne vont pas à l'écran */
    } else if (!mine) return;

    int r = tunnel_policy_rx(me, b->mesh->mode, src, pt, data, dlen);
    if (r != 0) { b->st.rx_refused++; b->st.last_refusal = r; return; }
    if (b->on_deliver) b->on_deliver(b->hctx, src, pt, data, dlen);
    else write_tunnel(b, sysid_of(src), pt, data, dlen);
    b->st.rx_delivered++;
}

void tunnel_bridge_tick(tunnel_bridge_t *b, uint32_t now_ms)
{
    uint8_t me = b->mesh->id, peer;
    if (b->no_peer_heartbeat) return;
    if (me == LP_NODE_DETECTOR) peer = LP_NODE_DROPPER;
    else if (me == LP_NODE_DROPPER) peer = LP_NODE_DETECTOR;
    else return;                                              /* la station sol parle déjà MAVLink à Mission Planner */
    if (!mesh_peer_up(b->mesh, peer)) { b->hb_started = 0; return; }
    if (b->hb_started && (uint32_t)(now_ms - b->last_hb_ms) < 1000u) return;

    uint8_t hb[9] = { 0, 0, 0, 0, 18 /* ONBOARD_CONTROLLER */, 8 /* AUTOPILOT_INVALID */, 0, 4 /* ACTIVE */, 3 };
    uint8_t out[MAV_MAX_FRAME];
    size_t n = mav_encode(MAVMSG_HEARTBEAT, hb, sizeof(hb), b->mav_seq++, sysid_of(peer), TUN_COMPID, out);
    if (n) b->uart_write(b->uctx, out, n);
    b->last_hb_ms = now_ms;
    b->hb_started = 1;
}
