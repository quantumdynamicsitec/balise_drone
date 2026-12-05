#include "mav_server.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MAV_CMD_NAV_WAYPOINT 16
#define MAV_CMD_DO_SET_SERVO 183
#define MAV_CMD_DO_SET_ROI_LOCATION 195
#define MAV_CMD_DO_SET_ROI   201
#define MAV_CMD_REQUEST_MESSAGE 512
#define MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES 520

#define MAV_FRAME_GLOBAL 0
#define MAV_FRAME_GLOBAL_RELATIVE_ALT 3
#define MAV_FRAME_GLOBAL_RELATIVE_ALT_INT 6

#define ACK_ACCEPTED 0
#define ACK_ERROR 1
#define ACK_UNSUPPORTED_FRAME 2
#define ACK_UNSUPPORTED 3
#define ACK_NO_SPACE 4
#define ACK_INVALID_SEQUENCE 13
#define ACK_DENIED 14

/* ---------- émission ---------- */

static void send_msg(mav_server_t *s, uint32_t id, const uint8_t *payload, uint8_t len)
{
    uint8_t buf[MAV_MAX_FRAME];
    size_t n = mav_encode(id, payload, len, s->seq++, s->sysid, s->compid, buf);
    if (n) s->io.write(s->io.ctx, buf, n);
}

void mav_server_status(mav_server_t *s, uint8_t severity, const char *text)
{
    uint8_t p[51];
    memset(p, 0, sizeof(p));
    p[0] = severity;
    size_t n = strlen(text);
    if (n > 50) n = 50;
    memcpy(&p[1], text, n);
    send_msg(s, MAVMSG_STATUSTEXT, p, sizeof(p));
}

static void send_heartbeat(mav_server_t *s)
{
    uint8_t p[9];
    memset(p, 0, sizeof(p));
    p[4] = 1;      /* MAV_TYPE_FIXED_WING */
    p[5] = 0;      /* MAV_AUTOPILOT_GENERIC : on ne se fait pas passer pour un ArduPilot */
    p[6] = 1;      /* MAV_MODE_FLAG_CUSTOM_MODE_ENABLED */
    p[7] = 3;      /* MAV_STATE_STANDBY */
    p[8] = 3;      /* version MAVLink */
    send_msg(s, MAVMSG_HEARTBEAT, p, sizeof(p));
}

static void send_ack(mav_server_t *s, uint8_t type, uint8_t mission_type)
{
    uint8_t p[4] = { s->gcs_sys, s->gcs_comp, type, mission_type };
    send_msg(s, MAVMSG_MISSION_ACK, p, sizeof(p));
}

static void send_count(mav_server_t *s, uint16_t count, uint8_t mission_type)
{
    uint8_t p[5];
    mav_put16(p, count); p[2] = s->gcs_sys; p[3] = s->gcs_comp; p[4] = mission_type;
    send_msg(s, MAVMSG_MISSION_COUNT, p, sizeof(p));
}

static void send_request_int(mav_server_t *s, uint16_t seq)
{
    uint8_t p[5];
    mav_put16(p, seq); p[2] = s->gcs_sys; p[3] = s->gcs_comp; p[4] = 0;
    send_msg(s, MAVMSG_MISSION_REQUEST_INT, p, sizeof(p));
}

static void send_item(mav_server_t *s, uint16_t seq, int as_int)
{
    const mav_item_t *it = &s->items[seq];
    uint8_t p[38];
    memset(p, 0, sizeof(p));
    mav_putf(&p[0], it->p1); mav_putf(&p[4], it->p2); mav_putf(&p[8], it->p3); mav_putf(&p[12], it->p4);
    if (as_int) {
        mav_put32(&p[16], (uint32_t)it->x); mav_put32(&p[20], (uint32_t)it->y);
    } else {
        mav_putf(&p[16], (float)((double)it->x / 1e7)); mav_putf(&p[20], (float)((double)it->y / 1e7));
    }
    mav_putf(&p[24], it->z);
    mav_put16(&p[28], seq);
    mav_put16(&p[30], it->cmd);
    p[32] = s->gcs_sys; p[33] = s->gcs_comp;
    p[34] = it->frame;
    p[35] = (seq == 0) ? 1 : 0;     /* current */
    p[36] = 1;                      /* autocontinue */
    send_msg(s, as_int ? MAVMSG_MISSION_ITEM_INT : MAVMSG_MISSION_ITEM, p, sizeof(p));
}

static void send_param(mav_server_t *s)
{
    uint8_t p[25];
    memset(p, 0, sizeof(p));
    mav_putf(&p[0], (float)s->sysid);
    mav_put16(&p[4], 1);          /* nombre de paramètres */
    mav_put16(&p[6], 0);          /* indice */
    memcpy(&p[8], "SYSID_THISMAV", 13);
    p[24] = 9;                    /* MAV_PARAM_TYPE_REAL32 */
    send_msg(s, MAVMSG_PARAM_VALUE, p, sizeof(p));
}

static void send_cmd_ack(mav_server_t *s, uint16_t cmd, uint8_t result)
{
    uint8_t p[3];
    mav_put16(p, cmd); p[2] = result;
    send_msg(s, MAVMSG_COMMAND_ACK, p, sizeof(p));
}

static void send_version(mav_server_t *s)
{
    uint8_t p[60];
    memset(p, 0, sizeof(p));
    /* MISSION_FLOAT (1) | MISSION_INT (4) | MAVLINK2 (8192) */
    mav_put32(&p[0], 1u | 4u | 8192u);
    send_msg(s, MAVMSG_AUTOPILOT_VERSION, p, sizeof(p));
}

/* ---------- plan <-> mission ---------- */

int mav_plan_to_items(const plan_t *p, mav_item_t *out, int max)
{
    int n = 0;
    if (p->n < 1 || max < 3) return 0;
    memset(&out[n], 0, sizeof(out[n]));
    out[n].frame = MAV_FRAME_GLOBAL; out[n].cmd = MAV_CMD_NAV_WAYPOINT;
    out[n].x = p->items[0].lat_e7; out[n].y = p->items[0].lon_e7; out[n].z = 0;
    n++;
    for (uint8_t i = 0; i < p->n; i++) {
        const plan_item_t *it = &p->items[i];
        if (n + 2 > max) return 0;
        memset(&out[n], 0, sizeof(out[n]));
        out[n].frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        out[n].x = it->lat_e7; out[n].y = it->lon_e7; out[n].z = it->alt_dm / 10.0f;
        if (it->kind == PLAN_IMPACT) {
            out[n].cmd = MAV_CMD_DO_SET_ROI; out[n].p1 = 3.0f;           /* MAV_ROI_LOCATION */
            n++;
        } else {
            out[n].cmd = MAV_CMD_NAV_WAYPOINT;
            n++;
            if (it->kind == PLAN_RELEASE) {
                memset(&out[n], 0, sizeof(out[n]));
                out[n].frame = MAV_FRAME_GLOBAL_RELATIVE_ALT; out[n].cmd = MAV_CMD_DO_SET_SERVO;
                out[n].p1 = (float)MAV_DROP_SERVO_CH; out[n].p2 = (float)MAV_DROP_PWM_OPEN;
                n++;
            }
        }
    }
    return n;
}

const char *mav_items_to_plan(const mav_item_t *it, int n, uint16_t plan_id, plan_t *out, uint8_t *err_code)
{
    memset(out, 0, sizeof(*out));
    out->plan_id = plan_id;
    int i = 0;
    *err_code = ACK_ERROR;
    if (n > 0 && it[0].frame == MAV_FRAME_GLOBAL && it[0].cmd == MAV_CMD_NAV_WAYPOINT) i = 1;   /* point home */

    for (; i < n; i++) {
        if (out->n >= PLAN_MAX_ITEMS) { *err_code = ACK_NO_SPACE; return "trop de points"; }
        const mav_item_t *m = &it[i];
        if (m->cmd != MAV_CMD_NAV_WAYPOINT && m->cmd != MAV_CMD_DO_SET_ROI && m->cmd != MAV_CMD_DO_SET_ROI_LOCATION) {
            *err_code = ACK_UNSUPPORTED; return "commande non geree";
        }
        if (m->frame != MAV_FRAME_GLOBAL_RELATIVE_ALT && m->frame != MAV_FRAME_GLOBAL_RELATIVE_ALT_INT) {
            *err_code = ACK_UNSUPPORTED_FRAME; return "altitude relative exigee";
        }
        float dm = m->z * 10.0f;
        if (!(dm >= -32000.0f && dm <= 32000.0f)) return "altitude hors limites";
        plan_item_t *p = &out->items[out->n];
        p->lat_e7 = m->x; p->lon_e7 = m->y; p->alt_dm = (int16_t)lroundf(dm);
        if (m->cmd == MAV_CMD_NAV_WAYPOINT) {
            p->kind = PLAN_WAYPOINT;
            if (i + 1 < n && it[i + 1].cmd == MAV_CMD_DO_SET_SERVO && (int)lroundf(it[i + 1].p1) == MAV_DROP_SERVO_CH) {
                p->kind = PLAN_RELEASE;
                i++;
            }
        } else {
            p->kind = PLAN_IMPACT;
        }
        out->n++;
    }
    int rc = plan_validate(out);
    if (rc == -4) return "il faut un largage (WP + servo) et un impact (ROI)";
    if (rc != 0) return "plan invalide";
    return NULL;
}

void mav_server_set_read_only(mav_server_t *s, int read_only) { s->read_only = (uint8_t)(read_only != 0); }

/* ---------- mise à jour du plan proposé ---------- */

void mav_server_set_plan(mav_server_t *s, const plan_t *p)
{
    s->up_active = 0;
    if (!p) { s->have_plan = 0; s->n_items = 0; return; }
    s->plan = *p;
    s->n_items = mav_plan_to_items(p, s->items, MAV_MAX_ITEMS);
    s->have_plan = (uint8_t)(s->n_items > 0);
    if (s->have_plan) {
        char t[51];
        if (s->read_only) snprintf(t, sizeof(t), "Plan %u en vol (lecture seule)", (unsigned)p->plan_id);
        else snprintf(t, sizeof(t), "Plan %u recu : lire les WPs", (unsigned)p->plan_id);
        mav_server_status(s, s->read_only ? MAV_SEV_INFO : MAV_SEV_WARNING, t);
    }
}

/* ---------- réception ---------- */

static int for_me(const mav_server_t *s, uint8_t target_sys) { return target_sys == 0 || target_sys == s->sysid; }

static void finish_upload(mav_server_t *s)
{
    plan_t np; uint8_t code;
    s->up_active = 0;
    const char *err = mav_items_to_plan(s->up_items, s->up_expected, s->plan.plan_id, &np, &code);
    if (err) {
        char t[51]; snprintf(t, sizeof(t), "Plan refuse : %s", err);
        mav_server_status(s, MAV_SEV_WARNING, t);
        send_ack(s, code, 0);
        return;
    }
    if (s->io.plan_from_gcs && s->io.plan_from_gcs(s->io.ctx, &np) != 0) {
        mav_server_status(s, MAV_SEV_WARNING, "Envoi impossible : reessayer");
        send_ack(s, ACK_ERROR, 0);
        return;
    }
    s->plan = np;
    s->n_items = mav_plan_to_items(&np, s->items, MAV_MAX_ITEMS);
    send_ack(s, ACK_ACCEPTED, 0);
    char t[51]; snprintf(t, sizeof(t), "Plan %u VALIDE : envoi au largueur", (unsigned)np.plan_id);
    mav_server_status(s, MAV_SEV_CRITICAL, t);
}

static void handle(mav_server_t *s, const mav_msg_t *m)
{
    const uint8_t *p = m->payload;
    if (m->msgid == MAVMSG_HEARTBEAT) return;
    s->gcs_sys = m->sysid; s->gcs_comp = m->compid;

    switch (m->msgid) {
    case MAVMSG_MISSION_REQUEST_LIST:
        if (!for_me(s, p[0])) return;
        s->up_active = 0;
        if (p[2] != 0) { send_count(s, 0, p[2]); return; }          /* fence / rally : listes vides */
        send_count(s, s->have_plan ? (uint16_t)s->n_items : 0, 0);
        break;

    case MAVMSG_MISSION_REQUEST:
    case MAVMSG_MISSION_REQUEST_INT: {
        if (!for_me(s, p[2])) return;
        uint16_t seq = mav_get16(p);
        if (p[4] != 0 || !s->have_plan || seq >= s->n_items) { send_ack(s, ACK_INVALID_SEQUENCE, p[4]); return; }
        send_item(s, seq, m->msgid == MAVMSG_MISSION_REQUEST_INT);
        break;
    }

    case MAVMSG_MISSION_COUNT: {
        if (!for_me(s, p[2])) return;
        uint16_t count = mav_get16(p);
        if (p[4] != 0) { send_ack(s, ACK_UNSUPPORTED, p[4]); return; }
        if (s->read_only) {
            mav_server_status(s, MAV_SEV_WARNING, "Mode automatique : lecture seule");
            send_ack(s, ACK_DENIED, 0);
            return;
        }
        if (!s->have_plan) {
            mav_server_status(s, MAV_SEV_WARNING, "Aucun plan en attente : ecriture refusee");
            send_ack(s, ACK_ERROR, 0);
            return;
        }
        if (count == 0) { send_ack(s, ACK_ERROR, 0); return; }
        if (count > MAV_MAX_ITEMS) { send_ack(s, ACK_NO_SPACE, 0); return; }
        s->up_active = 1; s->up_expected = count; s->up_next = 0; s->up_retries = 0;
        s->up_last = s->io.now_ms(s->io.ctx);
        send_request_int(s, 0);
        break;
    }

    case MAVMSG_MISSION_ITEM:
    case MAVMSG_MISSION_ITEM_INT: {
        if (!s->up_active || !for_me(s, p[32])) return;
        uint16_t seq = mav_get16(&p[28]);
        s->up_last = s->io.now_ms(s->io.ctx);
        if (seq != s->up_next) { send_request_int(s, s->up_next); return; }
        mav_item_t *it = &s->up_items[seq];
        it->p1 = mav_getf(&p[0]); it->p2 = mav_getf(&p[4]); it->p3 = mav_getf(&p[8]); it->p4 = mav_getf(&p[12]);
        if (m->msgid == MAVMSG_MISSION_ITEM_INT) { it->x = (int32_t)mav_get32(&p[16]); it->y = (int32_t)mav_get32(&p[20]); }
        else { it->x = (int32_t)lround((double)mav_getf(&p[16]) * 1e7); it->y = (int32_t)lround((double)mav_getf(&p[20]) * 1e7); }
        it->z = mav_getf(&p[24]);
        it->cmd = mav_get16(&p[30]);
        it->frame = p[34];
        s->up_next++;
        s->up_retries = 0;
        if (s->up_next >= s->up_expected) finish_upload(s);
        else send_request_int(s, s->up_next);
        break;
    }

    case MAVMSG_MISSION_CLEAR_ALL:
        if (!for_me(s, p[0])) return;
        if (s->read_only) {
            mav_server_status(s, MAV_SEV_WARNING, "Mode automatique : lecture seule");
            send_ack(s, ACK_DENIED, p[2]);
            return;
        }
        if (p[2] == 0 && s->have_plan) {
            uint16_t id = s->plan.plan_id;
            s->have_plan = 0; s->n_items = 0; s->up_active = 0;
            if (s->io.plan_rejected) s->io.plan_rejected(s->io.ctx, id);
            mav_server_status(s, MAV_SEV_WARNING, "Plan REJETE par l'operateur");
        }
        send_ack(s, ACK_ACCEPTED, p[2]);
        break;

    case MAVMSG_PARAM_REQUEST_LIST:
    case MAVMSG_PARAM_REQUEST_READ:
        if (for_me(s, m->msgid == MAVMSG_PARAM_REQUEST_LIST ? p[0] : p[2])) send_param(s);
        break;

    case MAVMSG_COMMAND_LONG: {
        if (!for_me(s, p[30])) return;
        uint16_t cmd = mav_get16(&p[28]);
        if (cmd == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES ||
            (cmd == MAV_CMD_REQUEST_MESSAGE && (int)lroundf(mav_getf(&p[0])) == MAVMSG_AUTOPILOT_VERSION)) {
            send_cmd_ack(s, cmd, 0);
            send_version(s);
        } else {
            send_cmd_ack(s, cmd, 3);   /* MAV_RESULT_UNSUPPORTED : ni armement, ni mode, ni vol */
        }
        break;
    }
    default:
        break;
    }
}

void mav_server_init(mav_server_t *s, uint8_t sysid, uint8_t compid, const mav_server_io_t *io)
{
    memset(s, 0, sizeof(*s));
    s->sysid = sysid; s->compid = compid; s->io = *io;
    s->gcs_sys = 255; s->gcs_comp = 190;
    mav_parser_init(&s->parser);
    s->last_hb = io->now_ms(io->ctx) - MAV_HB_MS;
}

void mav_server_feed(mav_server_t *s, const uint8_t *data, size_t n)
{
    mav_msg_t m;
    for (size_t i = 0; i < n; i++)
        if (mav_parse_byte(&s->parser, data[i], &m)) handle(s, &m);
}

void mav_server_tick(mav_server_t *s)
{
    uint32_t now = s->io.now_ms(s->io.ctx);
    if ((uint32_t)(now - s->last_hb) >= MAV_HB_MS) { s->last_hb = now; send_heartbeat(s); }

    if (s->up_active && (uint32_t)(now - s->up_last) >= MAV_REQ_TIMEOUT_MS) {
        if (s->up_retries >= MAV_REQ_MAX_RETRIES) {
            s->up_active = 0;
            mav_server_status(s, MAV_SEV_WARNING, "Ecriture interrompue : delai depasse");
            send_ack(s, ACK_ERROR, 0);
        } else {
            s->up_retries++; s->up_last = now;
            send_request_int(s, s->up_next);
        }
    }
}
