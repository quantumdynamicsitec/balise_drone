#include "mission_client.h"
#include <string.h>

static void send(mission_client_t *c, uint32_t id, const uint8_t *pl, uint8_t len)
{
    uint8_t out[MAV_MAX_FRAME];
    size_t n = mav_encode(id, pl, len, c->seq++, c->my_sysid, c->my_compid, out);
    if (n) c->write(c->ctx, out, n);
}

static void send_count(mission_client_t *c)
{
    uint8_t pl[5] = { 0 };
    mav_put16(pl, c->n);
    pl[2] = c->fc_sysid; pl[3] = c->fc_compid; pl[4] = 0;     /* mission_type : MAV_MISSION_TYPE_MISSION */
    send(c, MAVMSG_MISSION_COUNT, pl, sizeof(pl));
}

static void send_item(mission_client_t *c, uint16_t seq)
{
    const mc_item_t *it = &c->items[seq];
    uint8_t pl[38];
    memset(pl, 0, sizeof(pl));
    mav_putf(pl, it->p1); mav_putf(pl + 4, it->p2); mav_putf(pl + 8, it->p3); mav_putf(pl + 12, it->p4);
    mav_put32(pl + 16, (uint32_t)it->x); mav_put32(pl + 20, (uint32_t)it->y);
    mav_putf(pl + 24, it->z);
    mav_put16(pl + 28, seq);
    mav_put16(pl + 30, it->command);
    pl[32] = c->fc_sysid; pl[33] = c->fc_compid;
    pl[34] = it->frame;
    pl[35] = 0;                                             /* current : ArduPilot gère lui-même l'élément courant */
    pl[36] = 1;                                             /* autocontinue */
    pl[37] = 0;
    send(c, MAVMSG_MISSION_ITEM_INT, pl, sizeof(pl));
}

static void push(mission_client_t *c, uint16_t cmd, uint8_t frame, float p1, float p2, int32_t x, int32_t y, float z)
{
    mc_item_t *it = &c->items[c->n++];
    memset(it, 0, sizeof(*it));
    it->command = cmd; it->frame = frame; it->p1 = p1; it->p2 = p2; it->x = x; it->y = y; it->z = z;
}

void mc_init(mission_client_t *c, uint8_t fc_sysid, uint8_t servo_channel, uint16_t pwm_open, uint16_t pwm_closed, uint8_t start_auto,
             void (*write)(void *, const uint8_t *, size_t), void *ctx)
{
    memset(c, 0, sizeof(*c));
    c->fc_sysid = fc_sysid; c->fc_compid = 1;
    c->my_sysid = fc_sysid; c->my_compid = 191;
    c->servo_channel = servo_channel; c->pwm_open = pwm_open; c->pwm_closed = pwm_closed;
    c->start_auto = start_auto;
    c->write = write; c->ctx = ctx;
}

int mc_start(mission_client_t *c, const plan_t *p, uint32_t now_ms)
{
    if (c->state == MC_UPLOADING) return -1;
    if (plan_validate(p) != 0) return -2;
    c->n = 0;
    push(c, MAVCMD_NAV_WAYPOINT, MAVFRAME_GLOBAL, 0, 0, 0, 0, 0);               /* élément 0 : point de départ, remplacé par ArduPilot */
    for (uint8_t i = 0; i < p->n; i++) {
        const plan_item_t *it = &p->items[i];
        if (it->kind == PLAN_IMPACT) continue;
        push(c, MAVCMD_NAV_WAYPOINT, MAVFRAME_GLOBAL_RELATIVE_ALT_INT, 0, 0, it->lat_e7, it->lon_e7, (float)it->alt_dm / 10.0f);
        if (it->kind == PLAN_RELEASE) push(c, MAVCMD_DO_SET_SERVO, MAVFRAME_MISSION, (float)c->servo_channel, (float)c->pwm_open, 0, 0, 0);
    }
    push(c, MAVCMD_DO_SET_SERVO, MAVFRAME_MISSION, (float)c->servo_channel, (float)c->pwm_closed, 0, 0, 0);
    push(c, MAVCMD_NAV_RETURN_TO_LAUNCH, MAVFRAME_MISSION, 0, 0, 0, 0, 0);
    c->state = MC_UPLOADING;
    c->retries = 0;
    c->last_plan_id = p->plan_id;
    c->t_last_ms = now_ms;
    send_count(c);
    return 0;
}

void mc_on_msg(mission_client_t *c, const mav_msg_t *m, uint32_t now_ms)
{
    if (c->state != MC_UPLOADING || m->sysid != c->fc_sysid) return;
    if (m->msgid == MAVMSG_MISSION_REQUEST_INT || m->msgid == MAVMSG_MISSION_REQUEST) {
        uint16_t seq = mav_get16(m->payload);
        if (seq < c->n) { send_item(c, seq); c->t_last_ms = now_ms; c->retries = 0; }
    } else if (m->msgid == MAVMSG_MISSION_ACK) {
        if (m->payload[2] == 0) {                            /* MAV_MISSION_ACCEPTED */
            c->state = MC_DONE;
            if (c->start_auto) {
                uint8_t pl[33] = { 0 };
                mav_putf(pl, 1.0f); mav_putf(pl + 4, (float)PLANE_MODE_AUTO);
                mav_put16(pl + 28, MAVCMD_DO_SET_MODE);
                pl[30] = c->fc_sysid; pl[31] = c->fc_compid;
                send(c, MAVMSG_COMMAND_LONG, pl, sizeof(pl));
            }
        } else c->state = MC_FAILED;
    }
}

void mc_tick(mission_client_t *c, uint32_t now_ms)
{
    if (c->state != MC_UPLOADING || (uint32_t)(now_ms - c->t_last_ms) < MC_TIMEOUT_MS) return;
    if (c->retries >= MC_MAX_RETRIES) { c->state = MC_FAILED; return; }
    c->retries++;
    c->t_last_ms = now_ms;
    send_count(c);                                           /* l'autopilote redemande ensuite l'élément 0 */
}
