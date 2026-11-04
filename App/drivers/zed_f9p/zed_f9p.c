#include "zed_f9p.h"

#include <limits.h>
#include <math.h>
#include <string.h>

/* NAV-SAT has a U1 count and up to 255 fixed 12-byte records. */
#define UBX_MAX_PAYLOAD (8U + 12U * 255U)
#define UBX_INTERBYTE_TIMEOUT_MS 100U
#define GNSS_WEEK_MS 604800000U
#define EPOCH_TIMING_MARGIN_MS 500U
#define EPOCH_RESYNC_SAMPLES 3U
#define HEADING_CIRCLE_1E5DEG 36000000L

typedef struct {
  uint8_t st, cls, id, p[UBX_MAX_PAYLOAD], ca, cb;
  uint16_t len, pos;
} parser_t;
typedef struct {
  bool frame_seen, byte_seen, pvt_seen, rel_seen, invalid_fix_seen;
  uint32_t last_byte_ms, pvt_itow, rel_itow, invalid_fix_itow;
  bool epoch_resynced, pvt_time_resolved;
  uint8_t resync_samples;
  uint32_t resync_first_itow, resync_first_ms, resync_itow, resync_ms;
} receiver_t;

static parser_t parser[2];
static receiver_t receiver[2];
static gnss_sample_t sample[2];
static zed_f9p_stats_t stats[2];
static uint32_t pps_last;
static bool pps_seen;
static sensor_clock_fn_t event_clock;
static zed_f9p_ubx_observer_t ubx_observer;
static uint32_t source_epoch[2];
void zed_f9p_set_clock(sensor_clock_fn_t clock){event_clock=clock;}
void zed_f9p_set_observer(zed_f9p_ubx_observer_t observer){ubx_observer=observer;}

static bool valid_id(f9p_id_t id) { return id == F9P_A || id == F9P_B; }
static uint32_t u32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t i32(const uint8_t *p)
{
  uint32_t value = u32(p);
  return value <= INT32_MAX ? (int32_t)value : -1 - (int32_t)(UINT32_MAX - value);
}
static int32_t signed_byte(uint8_t value)
{
  return value < 128U ? (int32_t)value : (int32_t)value - 256;
}

/* iTOW is GNSS measurement time, never the monotonic timeout clock. */
static uint32_t epoch_delta(uint32_t next, uint32_t previous)
{
  return next >= previous ? next - previous : GNSS_WEEK_MS - previous + next;
}
static int epoch_order(uint32_t next, uint32_t previous)
{
  uint32_t delta = epoch_delta(next, previous);
  return delta == 0U ? 0 : (delta < GNSS_WEEK_MS / 2U ? 1 : -1);
}
static bool epoch_near(uint32_t a, uint32_t b)
{
  return epoch_delta(a, b) <= ZED_F9P_DATA_MAX_AGE_MS ||
         epoch_delta(b, a) <= ZED_F9P_DATA_MAX_AGE_MS;
}
static bool accept_epoch(uint32_t itow, bool *seen, uint32_t *previous,
                         zed_f9p_stats_t *t)
{
  int order;
  if (itow >= GNSS_WEEK_MS) {
    t->invalid_payloads++;
    return false;
  }
  order = *seen ? epoch_order(itow, *previous) : 1;
  if (order <= 0) {
    if (order == 0) t->duplicate_epochs++;
    else t->out_of_order_epochs++;
    return false;
  }
  *seen = true;
  *previous = itow;
  return true;
}
static void invalidate_pvt(f9p_id_t id)
{
  stats[id].pvt_valid = false;
  stats[id].rtk_state = 0U;
  sample[id].state = SENSOR_ERROR;
  sample[id].rtk_status = 0U;
  sample[id].ground_speed_valid = 0U;
  sample[id].velocity_vector_valid = 0U;
}
static void invalidate_heading(f9p_id_t id)
{
  stats[id].relpos_valid = false;
  stats[id].heading_valid = false;
}
static void note_invalid_fix(f9p_id_t id, uint32_t itow)
{
  receiver_t *r = &receiver[id];
  if (itow >= GNSS_WEEK_MS) return;
  if ((!r->pvt_seen || epoch_order(itow, r->pvt_itow) >= 0) &&
      (!r->invalid_fix_seen || epoch_order(itow, r->invalid_fix_itow) >= 0)) {
    r->invalid_fix_seen = true;
    r->invalid_fix_itow = itow;
    invalidate_pvt(id);
    if (!r->rel_seen || epoch_order(itow, r->rel_itow) >= 0) invalidate_heading(id);
  }
}
static bool fix_epoch_allowed(const receiver_t *r, uint32_t itow)
{
  return !r->invalid_fix_seen || epoch_order(itow, r->invalid_fix_itow) > 0;
}
/* Independently accepted PVT bounds a RELPOS phase recovery. A delayed
 * RELPOS (including a no-solution frame) may move its receipt anchor later;
 * the next real epoch must not be locked out forever by that transport delay.
 * This proof never changes the RELPOS order watermark or the 500 ms margin.
 * Candidate/rejected PVT, stale PVT and another receiver cannot supply proof. */
static bool relpos_pvt_proves_epoch(const receiver_t *r,
                                    const zed_f9p_stats_t *t,
                                    uint32_t itow, uint32_t now)
{
  uint32_t age = now - t->last_pvt_ms;
  if (!r->pvt_seen || !r->pvt_time_resolved || !t->pvt_valid ||
      age > ZED_F9P_DATA_MAX_AGE_MS) return false;
  if (epoch_order(itow, r->pvt_itow) < 0)
    return (uint64_t)epoch_delta(r->pvt_itow, itow) + age <=
        ZED_F9P_DATA_MAX_AGE_MS;
  return (uint64_t)epoch_delta(itow, r->pvt_itow) <=
      (uint64_t)age + EPOCH_TIMING_MARGIN_MS;
}
static bool pvt_discontinuity(const receiver_t *r, const zed_f9p_stats_t *t,
                              uint32_t itow, uint32_t now)
{
  if (!r->pvt_seen || itow >= GNSS_WEEK_MS || itow == r->pvt_itow) return false;
  return epoch_order(itow, r->pvt_itow) < 0 ||
      (uint64_t)epoch_delta(itow, r->pvt_itow) >
          (uint64_t)(uint32_t)(now - t->last_pvt_ms) + EPOCH_TIMING_MARGIN_MS;
}
static bool epoch_timing_matches(uint32_t advance, uint32_t elapsed)
{
  return advance > 0U &&
      (advance >= elapsed ? advance - elapsed : elapsed - advance) <= EPOCH_TIMING_MARGIN_MS;
}
/* A receiver can acquire/correct its week time without a UART reset. Require
 * stale old PVT plus three resolved, valid PVT epochs paced by the MCU clock.
 * No candidate, duplicate or RELPOS frame refreshes the accepted measurement.
 * All work and state are bounded; GNSS UTC never disciplines HAL_GetTick(). */
static bool resync_epoch(f9p_id_t id, uint32_t itow, uint32_t now,
                          bool fix_ok, bool time_resolved)
{
  receiver_t *r = &receiver[id];
  zed_f9p_stats_t *t = &stats[id];
  uint32_t step, elapsed;
  if (!fix_ok || !time_resolved || itow >= GNSS_WEEK_MS ||
      (uint32_t)(now - t->last_pvt_ms) <= ZED_F9P_DATA_MAX_AGE_MS) {
    r->resync_samples = 0U;
    return false;
  }
  if (r->resync_samples != 0U &&
      (uint32_t)(now - r->resync_ms) > ZED_F9P_DATA_MAX_AGE_MS)
    r->resync_samples = 0U;
  if (r->resync_samples != 0U && itow == r->resync_itow) return false;
  step = epoch_delta(itow, r->resync_itow);
  elapsed = now - r->resync_ms;
  if (r->resync_samples == 0U || step > ZED_F9P_DATA_MAX_AGE_MS ||
      !epoch_timing_matches(step, elapsed) ||
      !epoch_timing_matches(epoch_delta(itow, r->resync_first_itow),
                            now - r->resync_first_ms)) {
    r->resync_samples = 1U;
    r->resync_first_itow = itow;
    r->resync_first_ms = now;
  } else {
    r->resync_samples++;
  }
  r->resync_itow = itow;
  r->resync_ms = now;
  if (r->resync_samples < EPOCH_RESYNC_SAMPLES) return false;
  r->resync_samples = 0U;
  r->pvt_seen = r->rel_seen = r->invalid_fix_seen = false;
  r->epoch_resynced = true;
  invalidate_pvt(id);
  invalidate_heading(id);
  t->epoch_resyncs++;
  source_epoch[id]++;sample[id].source_epoch=source_epoch[id];sample[id].source_sequence=0;
  if(ubx_observer)ubx_observer(id,0xff,0xff,0,0,event_clock?event_clock():0,event_clock!=0,source_epoch[id]);
  return true;
}
static int32_t normalize_heading(int64_t heading)
{
  heading %= HEADING_CIRCLE_1E5DEG;
  if (heading < 0) heading += HEADING_CIRCLE_1E5DEG;
  return (int32_t)heading;
}

static void parse_pvt(f9p_id_t id, const uint8_t *p, uint32_t now)
{
  zed_f9p_stats_t *t = &stats[id];
  gnss_sample_t *s = &sample[id];
  receiver_t *r = &receiver[id];
  uint32_t itow = u32(p);
  uint8_t flags = p[21];
  int32_t lon = i32(p + 24), lat = i32(p + 28), speed = i32(p + 60);
  bool fix_ok = ((flags & 1U) != 0U) && (p[20] == 3U || p[20] == 4U) &&
                ((p[78] & 1U) == 0U) && ((flags >> 6) != 3U) &&
                lon >= -1800000000L && lon <= 1800000000L &&
                lat >= -900000000L && lat <= 900000000L &&
                u32(p + 40) != UINT32_MAX && u32(p + 44) != UINT32_MAX;
  t->nav_pvt_frames++;
  if (pvt_discontinuity(r, t, itow, now)) {
    if (!resync_epoch(id, itow, now, fix_ok, (p[11] & 7U) == 7U)) {
      t->out_of_order_epochs++;
      if (!fix_ok) { invalidate_pvt(id); invalidate_heading(id); }
      return;
    }
  } else {
    r->resync_samples = 0U;
  }
  /* A loss-of-fix report at the same epoch must still revoke the older fix. */
  if (!fix_ok) note_invalid_fix(id, itow);
  if (!accept_epoch(itow, &r->pvt_seen, &r->pvt_itow, t)) return;
  t->last_pvt_ms = now;
  r->pvt_time_resolved = (p[11] & 7U) == 7U;
  t->fix_type = p[20];
  t->num_sv = p[23];
  t->lon_e7 = lon;
  t->lat_e7 = lat;
  t->h_acc_mm = u32(p + 40);
  t->v_acc_mm = u32(p + 44);
  t->gnss_fix_ok = flags & 1U;
  t->diff_soln = (flags >> 1) & 1U;
  t->carr_soln = (flags >> 6) & 3U;
  t->pvt_valid = fix_ok && fix_epoch_allowed(r, itow);
  s->timestamp_ms = now;
  s->source_epoch=source_epoch[id];s->itow_ms=itow;s->source_sequence++;
  s->receive_tick_us=event_clock?event_clock():0;s->receive_time_valid=event_clock!=0;
  s->longitude_deg = (double)lon * 1e-7;
  s->latitude_deg = (double)lat * 1e-7;
  /* Existing LOCALIZATION alt contract is mean-sea-level height (hMSL). */
  s->height_m = (float)i32(p + 36) * 0.001F;
  s->ellipsoid_height_m = (double)i32(p + 32) * 0.001;
  s->horizontal_accuracy_m = (float)t->h_acc_mm * 0.001F;
  s->vertical_accuracy_m = (float)t->v_acc_mm * 0.001F;
  s->position_observed = (uint8_t)(lon >= -1800000000L && lon <= 1800000000L &&
      lat >= -900000000L && lat <= 900000000L && u32(p+40)!=UINT32_MAX);
  if (!t->pvt_valid) {
    t->invalid_payloads++;
    invalidate_pvt(id);
    return;
  }
  /* Course of motion is diagnostic only; it is not the vehicle attitude. */
  s->heading_deg = (float)normalize_heading(i32(p + 64)) * 1e-5F;
  s->ground_speed_mps = (float)speed * 0.001F;
  s->velocity_accuracy_mps = (float)u32(p + 68) * 0.001F;
  s->velocity_north_mps = (float)i32(p + 48) * 0.001F;
  s->velocity_east_mps = (float)i32(p + 52) * 0.001F;
  s->velocity_down_mps = (float)i32(p + 56) * 0.001F;
  s->ground_speed_valid = (uint8_t)(speed >= 0 && u32(p + 68) != UINT32_MAX);
  s->velocity_vector_valid = s->ground_speed_valid;
  s->state = SENSOR_ONLINE;
  t->rtk_state = (t->diff_soln && t->carr_soln == 1U) ? 2U :
                 (t->diff_soln && t->carr_soln == 2U) ? 3U : 1U;
  s->rtk_status = t->rtk_state;
}

/* Keep millimetre diagnostics, rounding signed 0.1 mm values to nearest mm. */
static bool relative_mm(const uint8_t *coarse, uint8_t fine, int32_t *out)
{
  int32_t hp = signed_byte(fine);
  int64_t tenth_mm, mm;
  if (hp < -99 || hp > 99) return false;
  tenth_mm = (int64_t)i32(coarse) * 100 + hp;
  mm = (tenth_mm + (tenth_mm < 0 ? -5 : 5)) / 10;
  if (mm < INT32_MIN || mm > INT32_MAX) return false;
  *out = (int32_t)mm;
  return true;
}
static void parse_relpos(f9p_id_t id, const uint8_t *p, uint32_t now)
{
  zed_f9p_stats_t *t = &stats[id];
  receiver_t *r = &receiver[id];
  uint32_t itow = u32(p + 4), flags = u32(p + 60);
  uint8_t carr = (uint8_t)((flags >> 3) & 3U);
  int32_t north=0,east=0,down=0,length=0;
  bool hp_n=relative_mm(p+8,p[32],&north),hp_e=relative_mm(p+12,p[33],&east);
  bool hp_d=relative_mm(p+16,p[34],&down),hp_l=relative_mm(p+20,p[35],&length);
  uint32_t reason=0U;
  if(p[0]!=1U)reason|=ZED_RELPOS_REJECT_VERSION;
  if(!(hp_n && hp_e && hp_d && hp_l))reason|=ZED_RELPOS_REJECT_HP;
  if(length<(int32_t)ZED_F9P_VEHICLE_BASELINE_MIN_MM ||
      length>(int32_t)ZED_F9P_VEHICLE_BASELINE_MAX_MM)reason|=ZED_RELPOS_REJECT_BASELINE;
  if(u32(p+52)>18000000U)reason|=ZED_RELPOS_REJECT_ACCURACY;
  if((flags&0x127U)!=0x127U)reason|=ZED_RELPOS_REJECT_FLAGS;
  if(flags&0xc0U)reason|=ZED_RELPOS_REJECT_REFERENCE;
  if(carr!=1U && carr!=2U)reason|=ZED_RELPOS_REJECT_CARRIER;
  if(!fix_epoch_allowed(r,itow))reason|=ZED_RELPOS_REJECT_FIX_EPOCH;
  t->raw_relpos_count++;t->raw_relpos_flags=flags;
  t->raw_relpos_baseline_mm=length>0?(uint32_t)length:0U;
  t->raw_relpos_heading_1e5deg=i32(p+24);t->raw_relpos_accuracy_1e5deg=u32(p+52);
  t->raw_relpos_itow_ms=itow;t->raw_relpos_received_ms=now;
  t->raw_relpos_reject_reason=reason;
  /* Seed from the new PVT domain, then advance on RELPOS's own local clock.
   * Loss of the PVT message stream must not expire fresh relative heading. */
  if (r->epoch_resynced && r->pvt_seen && itow < GNSS_WEEK_MS &&
      ((!r->rel_seen && !epoch_near(itow, r->pvt_itow)) ||
       (r->rel_seen && epoch_order(itow, r->rel_itow) > 0 &&
        (uint64_t)epoch_delta(itow, r->rel_itow) >
            (uint64_t)(uint32_t)(now - t->last_relposned_ms) + EPOCH_TIMING_MARGIN_MS &&
        !relpos_pvt_proves_epoch(r, t, itow, now)))) {
    t->out_of_order_epochs++;
    t->raw_relpos_reject_reason|=ZED_RELPOS_REJECT_TIMING;
    return;
  }
  /* Identical receiver, installation and payload gates; raw evidence above
   * is published even when one of these software gates rejects the epoch. */
  bool valid=reason==0U;
  t->nav_relposned_frames++;
  if (!valid && itow < GNSS_WEEK_MS &&
      (!r->rel_seen || epoch_order(itow, r->rel_itow) >= 0)) invalidate_heading(id);
  if (!accept_epoch(itow, &r->rel_seen, &r->rel_itow, t)) {
    t->raw_relpos_reject_reason|=ZED_RELPOS_REJECT_ORDER;return;
  }
  t->last_relposned_ms = now;
  t->rel_n_mm = north;
  t->rel_e_mm = east;
  t->rel_d_mm = down;
  t->baseline_mm = length > 0 ? (uint32_t)length : 0U;
  t->rel_heading_1e5deg = normalize_heading(i32(p + 24));
  t->rel_acc_heading_1e5deg = u32(p + 52);
  t->rel_carr_soln = carr;
  t->is_moving = (flags & 0x20U) != 0U;
  t->relpos_valid = valid;
  t->heading_valid = valid;
  if (!valid) {
    t->invalid_payloads++;
    return;
  }
  t->last_valid_baseline_mm = t->baseline_mm;
  t->last_valid_rel_heading_1e5deg = t->rel_heading_1e5deg;
  t->last_valid_vehicle_heading_1e5deg = normalize_heading(
      (int64_t)t->rel_heading_1e5deg + ZED_F9P_VEHICLE_HEADING_OFFSET_1E5DEG);
  t->last_valid_n_mm = north;
  t->last_valid_e_mm = east;
  t->last_valid_d_mm = down;
  t->last_valid_carr = carr;
  t->last_valid_tick_ms = now;
  t->last_valid_itow_ms=itow;
  t->has_valid_relpos = true;
  t->relpos_last_valid_count++;
}
static void parse_frame(f9p_id_t id, uint32_t now)
{
  parser_t *x = &parser[id];
  zed_f9p_stats_t *t = &stats[id];
  const uint8_t *p = x->p;
  if(ubx_observer)ubx_observer(id,x->cls,x->id,p,x->len,event_clock?event_clock():0,event_clock!=0,source_epoch[id]);
  t->valid_ubx_frames++;
  t->last_valid_frame_ms = now;
  t->online = true;
  receiver[id].frame_seen = true;
  if (x->cls != 1U) { t->unsupported_frames++; return; }
  switch (x->id) {
    case 0x07U:
      if (x->len == 92U) parse_pvt(id, p, now);
      else { t->length_errors++; invalidate_pvt(id); }
      break;
    case 0x03U:
      if (x->len == 16U) {
        t->nav_status_frames++;
        if (receiver[id].epoch_resynced && receiver[id].pvt_seen &&
            u32(p) < GNSS_WEEK_MS && !epoch_near(u32(p), receiver[id].pvt_itow) &&
            (!receiver[id].rel_seen || !epoch_near(u32(p), receiver[id].rel_itow))) {
          t->out_of_order_epochs++;
          break;
        }
        if ((p[5] & 1U) == 0U || (p[4] != 3U && p[4] != 4U))
          note_invalid_fix(id, u32(p));
      } else t->length_errors++;
      break;
    case 0x35U:
      if (x->len < 8U || x->len != 8U + 12U * p[5]) {
        t->length_errors++;
      } else if (p[4] != 1U) {
        t->invalid_payloads++;
      } else {
        t->nav_sat_frames++;
        t->sat_gps = t->sat_bds = t->sat_glonass = t->sat_galileo = 0U;
        for (uint16_t k = 0; k < p[5]; k++) {
          switch (p[8U + 12U * k]) {
            case 0U: t->sat_gps++; break;
            case 2U: t->sat_galileo++; break;
            case 3U: t->sat_bds++; break;
            case 6U: t->sat_glonass++; break;
            default: break;
          }
        }
      }
      break;
    case 0x3cU:
      if (x->len == 64U) parse_relpos(id, p, now);
      else { t->length_errors++; invalidate_heading(id); }
      break;
    default: t->unsupported_frames++; break;
  }
}

void zed_f9p_init(void)
{
  source_epoch[0]=source_epoch[1]=1;event_clock=0;ubx_observer=0;
  memset(parser, 0, sizeof(parser));
  memset(receiver, 0, sizeof(receiver));
  memset(sample, 0, sizeof(sample));
  sample[0].source_epoch=sample[1].source_epoch=1;
  memset(stats, 0, sizeof(stats));
  pps_last = 0U;
  pps_seen = false;
}
void zed_f9p_reset_stream(f9p_id_t id)
{
  if (!valid_id(id)) return;
  source_epoch[id]++;sample[id].source_epoch=source_epoch[id];sample[id].source_sequence=0;
  sample[id].receive_time_valid=0;
  if(ubx_observer)ubx_observer(id,0xff,0xff,0,0,event_clock?event_clock():0,event_clock!=0,source_epoch[id]);
  parser[id].st = 0U;
  parser[id].len = parser[id].pos = 0U;
  receiver[id].byte_seen = false;
  receiver[id].frame_seen = false;
  receiver[id].resync_samples = 0U;
  stats[id].online = false;
  stats[id].raw_relpos_reject_reason|=ZED_RELPOS_REJECT_STREAM;
  invalidate_pvt(id);
  invalidate_heading(id);
}
void zed_f9p_rx_byte(f9p_id_t id, uint8_t b, uint32_t now)
{
  parser_t *x;
  zed_f9p_stats_t *t;
  receiver_t *r;
  if (!valid_id(id)) return;
  x = &parser[id]; t = &stats[id]; r = &receiver[id];
  if (x->st != 0U && r->byte_seen &&
      (uint32_t)(now - r->last_byte_ms) > UBX_INTERBYTE_TIMEOUT_MS) {
    x->st = 0U;
    t->parser_timeouts++;
  }
  t->rx_bytes++;
  r->byte_seen = true;
  r->last_byte_ms = now;
  t->last_rx_ms = now;
  switch (x->st) {
    case 0: x->st = b == 0xb5U ? 1U : 0U; break;
    case 1: x->st = b == 0x62U ? 2U : (b == 0xb5U ? 1U : 0U); break;
    case 2: x->cls = b; x->ca = b; x->cb = b; x->st = 3U; break;
    case 3: x->id = b; x->ca += b; x->cb += x->ca; x->st = 4U; break;
    case 4: x->len = b; x->ca += b; x->cb += x->ca; x->st = 5U; break;
    case 5:
      x->len |= (uint16_t)b << 8;
      x->ca += b; x->cb += x->ca; x->pos = 0U;
      if (x->len > UBX_MAX_PAYLOAD) { t->length_errors++; x->st = b == 0xb5U ? 1U : 0U; }
      else x->st = x->len != 0U ? 6U : 7U;
      break;
    case 6:
      x->p[x->pos++] = b; x->ca += b; x->cb += x->ca;
      if (x->pos >= x->len) x->st = 7U;
      break;
    case 7:
      if (b == x->ca) x->st = 8U;
      else { t->checksum_errors++; x->st = b == 0xb5U ? 1U : 0U; }
      break;
    case 8:
      if (b == x->cb) { parse_frame(id, now); x->st = 0U; }
      else { t->checksum_errors++; x->st = b == 0xb5U ? 1U : 0U; }
      break;
    default: x->st = 0U; break;
  }
}
void zed_f9p_poll(uint32_t now)
{
  for (unsigned i = 0; i < 2U; i++) {
    zed_f9p_stats_t *t = &stats[i];
    bool online = receiver[i].frame_seen &&
                  (uint32_t)(now - t->last_valid_frame_ms) <= ZED_F9P_DATA_MAX_AGE_MS;
    if (t->online && !online) t->timeout_events++;
    t->online = online;
    if (!online || !receiver[i].pvt_seen ||
        (uint32_t)(now - t->last_pvt_ms) > ZED_F9P_DATA_MAX_AGE_MS) {
      invalidate_pvt((f9p_id_t)i);
      sample[i].state = SENSOR_TIMEOUT;
    }
    if (!online || !receiver[i].rel_seen ||
        (uint32_t)(now - t->last_relposned_ms) > ZED_F9P_DATA_MAX_AGE_MS)
      invalidate_heading((f9p_id_t)i);
  }
}
const gnss_sample_t *zed_f9p_latest(f9p_id_t id)
{
  return valid_id(id) ? &sample[id] : NULL;
}
const zed_f9p_stats_t *zed_f9p_stats(f9p_id_t id)
{
  return valid_id(id) ? &stats[id] : NULL;
}
bool zed_f9p_heading_is_fresh(f9p_id_t id, uint32_t now)
{
  const zed_f9p_stats_t *t;
  if (!valid_id(id)) return false;
  t = &stats[id];
  return t->online && t->has_valid_relpos && t->relpos_valid && t->heading_valid &&
         (uint32_t)(now - t->last_valid_tick_ms) <= ZED_F9P_DATA_MAX_AGE_MS;
}
void zed_f9p_inject_simulated(f9p_id_t id, const gnss_sample_t *s)
{
  receiver_t *r;
  zed_f9p_stats_t *t;
  if (!valid_id(id) || s == NULL) return;
  r = &receiver[id]; t = &stats[id];
  if (r->pvt_seen && s->timestamp_ms == sample[id].timestamp_ms) {
    if (s->state != SENSOR_ONLINE) invalidate_pvt(id);
    return;
  }
  sample[id] = *s;
  r->pvt_seen = r->frame_seen = true;
  t->last_pvt_ms = t->last_valid_frame_ms = s->timestamp_ms;
  t->online = true;
  t->pvt_valid = s->state == SENSOR_ONLINE && isfinite(s->latitude_deg) &&
                 isfinite(s->longitude_deg) && isfinite(s->height_m) &&
                 s->latitude_deg >= -90.0 && s->latitude_deg <= 90.0 &&
                 s->longitude_deg >= -180.0 && s->longitude_deg <= 180.0;
  if (!t->pvt_valid) invalidate_pvt(id);
  if (!isfinite(s->ground_speed_mps) || s->ground_speed_mps < 0.0F)
    sample[id].ground_speed_valid = 0U;
  if (!isfinite(s->velocity_north_mps) || !isfinite(s->velocity_east_mps) ||
      !isfinite(s->velocity_down_mps)) sample[id].velocity_vector_valid = 0U;
}
void zed_f9p_pps_capture(uint32_t ticks)
{
  stats[F9P_A].pps_count++;
  if (pps_seen) stats[F9P_A].pps_period_ticks = ticks - pps_last;
  pps_last = ticks;
  pps_seen = true;
}
