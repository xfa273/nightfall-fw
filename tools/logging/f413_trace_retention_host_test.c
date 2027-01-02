/* Real FRAM serializer, auto logger and dump entry points; no hardware access. */
#include "f413_trace_log.h"
#include "f413_trace_diag.h"
#include "f413_trace_flags.h"
#include "trace.h"
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t storage[640U * 1024U], before[sizeof(storage)];
static uint32_t area_bytes, tick;
static unsigned writes, erases, fail_at_write;
static nvm_status_t read_status = NVM_STATUS_OK, write_status = NVM_STATUS_OK;
static uint8_t output[4U * 1024U * 1024U];
static size_t output_len;
static uint8_t mode;

nvm_status_t nvm_get_area_info(nvm_area_t area, nvm_area_info_t* out)
{
  assert(area == NVM_AREA_TRACE_LOG);
  *out = (nvm_area_info_t){area, 0x60000, area_bytes, 0};
  return NVM_STATUS_OK;
}
nvm_status_t nvm_read(nvm_area_t area, uint32_t off, void* out, size_t len)
{
  assert(area == NVM_AREA_TRACE_LOG && off <= area_bytes && len <= area_bytes - off);
  if (read_status != NVM_STATUS_OK) return read_status;
  assert(len <= sizeof(nvm_trace_log_record_t));
  memcpy(out, storage + off, len);
  return NVM_STATUS_OK;
}
nvm_status_t nvm_write(nvm_area_t area, uint32_t off, const void* data, size_t len)
{
  assert(area == NVM_AREA_TRACE_LOG && off <= area_bytes && len <= area_bytes - off);
  if (write_status != NVM_STATUS_OK) return write_status;
  if (fail_at_write && writes == fail_at_write) return NVM_STATUS_HW_ERROR;
  assert(len <= sizeof(nvm_trace_log_record_t));
  memcpy(storage + off, data, len);
  writes++;
  return NVM_STATUS_OK;
}
nvm_status_t nvm_erase(nvm_area_t area)
{
  assert(area == NVM_AREA_TRACE_LOG);
  erases++; /* Actual F413 FRAM erase is a no-op. */
  return NVM_STATUS_OK;
}
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }
bool f413_diag_require_nvm_writes(void) { return false; }
void trace_write(const char* data, size_t len)
{
  assert(len < sizeof(output) - output_len);
  memcpy(output + output_len, data, len);
  output_len += len;
  output[output_len] = 0;
}
int trace_printf(const char* fmt, ...)
{
  char line[2048];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  assert(n >= 0 && (size_t)n < sizeof(line));
  trace_write(line, (size_t)n);
  return n;
}
static void sample(nvm_trace_log_record_t* out, uint32_t seq, uint32_t ts, uint16_t flags)
{
  memset(out, 0, sizeof(*out));
  out->seq = seq;
  out->timestamp_ms = ts;
  out->op_mode = mode;
  out->op_case = 0;
  out->op_sub = 2;
  out->test_id = 12;
  out->target_velocity_mm_s = 2200;
  out->real_omega_mdps = -1500000;
  out->flags = flags;
}
static void capture(uint8_t op_mode, uint32_t ts, uint32_t count)
{
  mode = op_mode;
  f413_trace_log_auto_start();
  assert(f413_trace_log_auto_is_enabled());
  f413_trace_log_set_mode_flags(NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
  unsigned saved_writes = writes;
  for (uint32_t i = 0; i < count; ++i)
  {
    f413_trace_log_auto_tick_sample(ts + i);
    f413_trace_log_auto_step();
  }
  assert(writes == saved_writes); /* No FRAM traffic during motion. */
  f413_trace_log_auto_stop();
  assert(!f413_trace_log_auto_is_enabled());
}
static void save_dump(const char* dir, const char* name, bool binary)
{
  unsigned saved_writes = writes, saved_erases = erases;
  output_len = 0;
  if (binary) f413_trace_diag_run_dump_bin_all_once();
  else f413_trace_diag_run_dump_csv_all_once();
  assert(writes == saved_writes && erases == saved_erases);
  assert(output_len > 0);
  char path[1024];
  int n = snprintf(path, sizeof(path), "%s/%s", dir, name);
  assert(n > 0 && (size_t)n < sizeof(path));
  FILE* file = fopen(path, "wb");
  assert(file && fwrite(output, 1, output_len, file) == output_len);
  assert(fclose(file) == 0);
}
static void finalize(nvm_trace_log_header_t* h)
{
  const uint8_t* bytes = (const uint8_t*)h;
  h->crc = 0;
  for (size_t i = 16; i < sizeof(*h); ++i) h->crc += bytes[i];
}
static void check_path_staging(uint32_t prepare_period, uint32_t retained)
{
  /* Durations from the 2026-09-27 18:37 mode4/case3 capture. Even an empty
   * FRAM cannot prevent RAM overflow when preparation is sampled at 1 ms. */
  const uint32_t prepare_ms = 2371U, motion_ms = 2880U, start_ms = 10000U;
  const uint32_t prepare_count = (prepare_ms + prepare_period - 1U) / prepare_period;
  uint32_t expected = prepare_count + motion_ms;
  const bool overflow = expected > F413_TRACE_COMPACT_USABLE_RECORDS;
  if (overflow) expected = F413_TRACE_COMPACT_USABLE_RECORDS;
  area_bytes = sizeof(storage);
  assert(nvm_trace_log_format() == NVM_STATUS_OK);
  f413_trace_log_set_period_ms(1U);
  capture(3, 1000U, retained);

  output_len = 0;
  mode = 4;
  unsigned saved_writes = writes, saved_erases = erases;
  f413_trace_log_set_period_ms(prepare_period);
  f413_trace_log_auto_start();
  assert(f413_trace_log_auto_is_enabled());
  f413_trace_log_set_mode_flags(NIGHTFALL_F413_TRACE_MODE_MOTOR_COAST_FLAG);
  for (uint32_t i = 0; i < prepare_ms + motion_ms; ++i)
  {
    if (i == prepare_ms)
    {
      f413_trace_log_set_period_ms(F413_TRACE_LOG_PATH_MOTION_PERIOD_MS);
      f413_trace_log_set_mode_flags(NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
    }
    f413_trace_log_auto_tick_sample(start_ms + i);
    f413_trace_log_auto_step();
  }
  assert(writes == saved_writes && erases == saved_erases);
  f413_trace_log_auto_stop();
  assert(strstr((char*)output, overflow ? "overflow=1" : "overflow=0") != NULL);
  nvm_trace_log_header_t h;
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK);
  assert(h.total_records == retained + expected);
  for (uint32_t i = 0; i < expected; ++i)
  {
    nvm_trace_log_record_t rec;
    assert(nvm_trace_log_read_latest(expected - 1U - i, &rec) == NVM_STATUS_OK);
    assert(rec.op_mode == 4 && rec.seq == i);
    const uint32_t elapsed = i < prepare_count ? i * prepare_period :
        prepare_ms + i - prepare_count;
    assert(rec.timestamp_ms == start_ms + elapsed);
    if (i >= prepare_count)
      assert(rec.flags & NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG);
  }
  printf("PASS: path staging prepare=%ums retained=%u accepted=%u overflow=%u\n",
         (unsigned)prepare_period, (unsigned)retained, (unsigned)expected, overflow);
}
static bool use_path;
bool f413_strobe_selected(void) { return use_path; }

static void changing(nvm_trace_log_record_t* out, uint32_t seq, uint32_t ts, uint16_t flags)
{
  sample(out, seq, ts, flags);
  out->target_distance_x1000 = seq * 500;
  out->target_angle_mdeg = -(int32_t)(seq * 405);
  out->angle_mdeg = -(int32_t)(seq * 406);
  out->distance_mm = seq / 2;
  out->real_velocity_mm_s = 480 + seq % 41;
  out->accel_velocity_mm_s = 490 + seq % 23;
  out->real_omega_mdps = -400000 + (int)(seq % 129) * 100;
  out->gyro_z_raw_mdps = out->real_omega_mdps + 100;
  out->accel_forward_mm_s2 = (int)(seq % 7) * 510 - 1000;
  out->motor_out_l = seq % 23;
  out->motor_out_r = -(int)(seq % 37);
  out->encoder_l = -3;
  out->encoder_r = 3;
  out->adc_fr = seq;
  out->reserved_i32_1 = -123456 + (int)seq;
  out->reserved_u16_0 = 0xbeef;
}

static void full_path(uint32_t count, uint32_t expected)
{
  const uint16_t motor = NIGHTFALL_F413_TRACE_MODE_MOTOR_FWD_FLAG;
  unsigned saved_writes = writes, saved_erases = erases;
  output_len = 0U;
  mode = 2;
  use_path = true;
  f413_trace_log_config(changing, NULL, NULL);
  f413_trace_log_set_period_ms(10);
  f413_trace_log_path_start(false);
  assert(f413_trace_log_auto_is_enabled());
  for (uint32_t i = 0; i < count; ++i)
  {
    if (i == 1207) f413_trace_log_set_mode_flags(motor);
    if (i == 7816) f413_trace_log_set_mode_flags(0);
    /* A repeated HAL time and catch-up must not swallow a control tick. */
    f413_trace_log_auto_tick_sample(34450 + i - (i == 2000));
    f413_trace_log_auto_step();
  }
  assert(writes == saved_writes && erases == saved_erases);
  f413_trace_log_auto_stop();
  assert(strstr((char*)output, expected < count ? "overflow=1" : "overflow=0 dropped=0"));
  printf("%s", output);
  nvm_trace_log_header_t h;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK);
  assert(h.version == (expected < count ? NVM_TRACE_PATH_INCOMPLETE : expected > 6301 ? NVM_TRACE_PATH_VERSION : NVM_TRACE_LOG_SCHEMA_VERSION));
  assert(h.total_records == expected);
  assert(erases == saved_erases);
  for (uint32_t j = 0; j < expected; ++j)
  {
    nvm_trace_log_record_t rec, want;
    assert(nvm_trace_log_read_latest(expected-1-j, &rec) == NVM_STATUS_OK);
    changing(&want, j, 34450 + j - (j == 2000), 0x8000 | ((j >= 1207 && j < 7816) ? motor : 0U));
    want.adc_fr -= j % 4U;
    want.reserved_i32_1 -= j % 4U;
    assert(memcmp(&rec, &want, sizeof(rec)) == 0);
  }
  use_path = false;
  f413_trace_log_config(sample, NULL, NULL);
}

static void yaw_sample(nvm_trace_log_record_t* out, uint32_t seq, uint32_t ts, uint16_t flags)
{
  sample(out, seq, ts, flags);
  out->op_mode = 8;
  out->op_case = mode;
  out->op_sub = 255;
  out->test_id = mode == 5 ? 'D' : 'Y';
  out->angle_mdeg = -1800123;
  out->reserved_i32_0 = -123456789;
  out->reserved_i32_1 = (int32_t)(0xFFFF0000U + seq);
  out->reserved_i32_2 = -384;
  out->reserved_i32_3 = mode == 5 ? 3100 : (33000U << 16 | 3100U);
  out->reserved_u16_0 = mode == 5 ? 0xC702 : 0xC802;
  out->reserved_u16_1 = 254;
  out->encoder_l = -2;
  out->encoder_r = 3;
}

static void check_yaw_pair(const char* dir)
{
  nvm_trace_log_record_t rec;
  f413_trace_log_config(yaw_sample, NULL, NULL);
  for (mode = 5; mode <= 6; ++mode)
  {
    const unsigned stride = mode == 5 ? 10 : 5;
    const unsigned count = mode == 5 ? 3200 : 2700;
    f413_trace_log_sampled_start(stride);
    const unsigned start_writes = writes;
    for (unsigned t = 0; t < count * stride + 1; ++t)
    {
      f413_trace_log_auto_tick_sample(t - (t == 10));
      f413_trace_log_auto_step();
    }
    assert(writes == start_writes);
    f413_trace_log_auto_stop();
    assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK);
    assert(rec.seq == count - 1 && rec.timestamp_ms == count * stride - 1);
    assert(rec.encoder_l == -2 * (int)stride && rec.encoder_r == 3 * (int)stride);
    assert(rec.angle_mdeg == -1800123 && rec.op_mode == 8 && rec.op_case == mode);
    assert(rec.reserved_i32_0 == -123456789 && rec.reserved_i32_1 == (int32_t)(0xFFFF0000U+count-4));
    assert(rec.reserved_i32_2 == -384 && (uint32_t)rec.reserved_i32_3 == (mode == 5 ? 3100U : (33000U << 16 | 3100U)));
    assert(rec.reserved_u16_0 == (mode == 5 ? 0xC702 : 0xC802) && rec.reserved_u16_1 == 254);
  }
  assert(nvm_trace_log_read_latest(5899, &rec) == NVM_STATUS_OK);
  assert(rec.seq == 0 && rec.op_case == 5 && rec.test_id == 'D');
  save_dump(dir, "yaw.csv", false);
  assert(strstr((char*)output, "#yaw_test=tim5_stride=10,integrator_us=1000"));
  assert(strstr((char*)output, "#yaw_test=tim5_stride=5,integrator_us=imu_clock"));
  assert(strstr((char*)output, "#yaw_clock_if_marked="));
  f413_trace_log_config(sample, NULL, NULL);
  capture(3, 0, 8);
  assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK && rec.seq == 7);
}

static void paired_sample(nvm_trace_log_record_t* out, uint32_t seq, uint32_t ts, uint16_t flags)
{
  changing(out, seq, ts, flags);
  out->op_case = 4;
  out->encoder_l = ts % 2 ? 3 : 1;
}

static void check_round_trip(void)
{
  const unsigned initial_writes = writes;
  mode = 2;
  use_path = true;
  f413_trace_log_config(paired_sample, NULL, NULL);
  f413_trace_log_path_start(true);
  for (uint32_t i = 0; i < 16201; ++i)
  {
    f413_trace_log_auto_tick_sample(i - (i == 301));
    f413_trace_log_auto_step();
  }
  assert(writes == initial_writes);
  f413_trace_log_auto_stop();
  nvm_trace_log_header_t h;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK);
  assert(h.version == NVM_TRACE_PATH_VERSION && h.total_records == 8100);
  for (unsigned j = 0; j < 8100; ++j)
  {
    nvm_trace_log_record_t r;
    assert(nvm_trace_log_read_latest(8099 - j, &r) == NVM_STATUS_OK);
    assert(r.seq == j && r.timestamp_ms == j * 2 + 1 - (j == 150));
    assert(r.test_id == 'R' && r.encoder_l == (j == 150 ? 2 : 4) && r.encoder_r == 6);
  }
  output_len = 0;
  f413_trace_diag_run_dump_csv_all_once();
  assert(strstr((char*)output, "#path_round_trip=1"));
  assert(strstr((char*)output, "#path_trace=prepare_period_ms=2,motion_period_ms=2"));
  assert(strstr((char*)output, "#encoder_delta_ticks=2"));
  assert(strstr((char*)output, "#trace_period_us=2002"));
  puts("PASS: 2-tick path, encoder sums, CSV metadata and deferred writes");
  use_path = false;
  f413_trace_log_config(sample, NULL, NULL);
}

static void noisy(nvm_trace_log_record_t* out, uint32_t seq, uint32_t ts, uint16_t flags)
{
  uint32_t seed = seq + 17U;
  uint8_t* bytes = (uint8_t*)out;
  for (size_t j = 0; j < sizeof(*out); ++j)
  {
    seed = seed * 1664525U + 1013904223U;
    bytes[j] = (uint8_t)(seed >> 24);
  }
  out->seq = seq;
  out->timestamp_ms = ts;
  out->flags = flags;
}

static void check_interrupted_path(void)
{
  nvm_trace_log_header_t h;
  nvm_trace_log_record_t rec;
  use_path = true;
  f413_trace_log_config(changing, NULL, NULL);
  f413_trace_log_path_start(false);
  for (unsigned i = 0; i < 8317; ++i) f413_trace_log_auto_tick_sample(i);
  fail_at_write = writes + 160U;
  f413_trace_log_auto_stop();
  fail_at_write = 0U;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK && h.version == NVM_TRACE_PATH_INCOMPLETE);
  assert(h.total_records == 128);
  assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK && rec.seq == 127);
  assert(nvm_trace_log_read_latest(128, &rec) == NVM_STATUS_NOT_FOUND);
  /* Deliberately incompressible samples must not overrun the workspace. */
  f413_trace_log_config(noisy, NULL, NULL);
  f413_trace_log_path_start(false);
  for (unsigned i = 0; i < 9000; ++i) f413_trace_log_auto_tick_sample(i);
  f413_trace_log_auto_stop();
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK && h.version == NVM_TRACE_PATH_INCOMPLETE);
  assert(h.total_records > 0 && h.total_records < 9000);
  assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK && rec.timestamp_ms == h.total_records-1);
  output_len = 0;
  f413_trace_diag_run_dump_csv_all_once();
  assert(strstr((char*)output, "#trace_path_incomplete=1"));
  use_path = false;
  f413_trace_log_config(sample, NULL, NULL);
}

int main(int argc, char** argv)
{
  assert(argc == 2);
  nvm_trace_log_header_t h;
  nvm_trace_log_record_t rec;
  area_bytes = sizeof(h) + 8U * sizeof(rec);
  f413_trace_log_config(sample, NULL, NULL);
  assert(nvm_trace_log_open(NULL) == NVM_STATUS_INVALID_ARG);
  for (unsigned blank = 0; blank < 2; ++blank)
  {
    memset(storage, blank ? 0xFF : 0, sizeof(storage));
    writes = erases = 0;
    assert(nvm_trace_log_open(&h) == NVM_STATUS_OK);
    assert(h.total_records == 0 && h.record_capacity == 8);
    assert(writes == 1 && erases == 1);
  }

  /* Existing v6 records survive reopening, matching an upgrade or reboot. */
  capture(3, 1000, 4);
  memcpy(before, storage, sizeof(storage));
  unsigned saved_writes = writes, saved_erases = erases;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK);
  assert(writes == saved_writes && erases == saved_erases);
  assert(memcmp(before, storage, sizeof(storage)) == 0);
  capture(4, 2000, 1);
  capture(5, 10, 1); /* Reboot timestamp + consecutive one-sample sessions. */
  assert(erases == saved_erases);
  assert(memcmp(before + sizeof(h), storage + sizeof(h), 4 * sizeof(rec)) == 0);
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK && h.total_records == 6);
  assert(nvm_trace_log_read_latest(5, &rec) == NVM_STATUS_OK && rec.seq == 0 && rec.op_mode == 3);
  assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK && rec.seq == 0 && rec.op_mode == 5);
  save_dump(argv[1], "full.raw", true);
  save_dump(argv[1], "full.csv", false);
  /* An empty run must not delete records or create a phantom session. */
  capture(6, 3000, 0);
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK && h.total_records == 6);

  capture(7, 4000, 4);
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK && h.total_records == 10);
  assert(nvm_trace_log_read_latest(7, &rec) == NVM_STATUS_OK && rec.seq == 2 && rec.op_mode == 3);
  assert(nvm_trace_log_read_latest(8, &rec) == NVM_STATUS_NOT_FOUND);
  save_dump(argv[1], "wrapped.raw", true);
  save_dump(argv[1], "wrapped.csv", false);

  /* Format/version/checksum errors must never silently wipe retained data. */
  for (unsigned kind = 0; kind < 3; ++kind)
  {
    nvm_trace_log_header_t bad = h;
    if (kind == 0) bad.magic ^= 1U;
    if (kind == 1) bad.version -= 0x10000U;
    if (kind == 2) bad.crc ^= 1U;
    memcpy(storage, &bad, sizeof(bad));
    memcpy(before, storage, sizeof(storage));
    saved_writes = writes; saved_erases = erases;
    assert(nvm_trace_log_open(&bad) != NVM_STATUS_OK);
    f413_trace_log_auto_start();
    assert(!f413_trace_log_auto_is_enabled());
    assert(writes == saved_writes && erases == saved_erases);
    assert(memcmp(before, storage, sizeof(storage)) == 0);
  }
  memcpy(storage, &h, sizeof(h));
  read_status = NVM_STATUS_HW_ERROR;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_HW_ERROR);
  read_status = NVM_STATUS_NOT_FOUND;
  assert(nvm_trace_log_open(&h) == NVM_STATUS_NOT_FOUND);
  read_status = NVM_STATUS_OK;
  write_status = NVM_STATUS_HW_ERROR;
  nvm_trace_log_header_t prior = h;
  assert(nvm_trace_log_append_cached(&h, &rec, 1) == NVM_STATUS_HW_ERROR);
  assert(memcmp(&h, &prior, sizeof(h)) == 0);
  write_status = NVM_STATUS_OK;
  assert(writes == saved_writes && erases == saved_erases);

  h.total_records = UINT32_MAX;
  finalize(&h);
  assert(nvm_trace_log_commit_header(&h) == NVM_STATUS_OK);
  assert(nvm_trace_log_append(&rec) == NVM_STATUS_OK);
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK && h.total_records == UINT32_MAX);
  assert(nvm_trace_log_read_latest(7, &rec) == NVM_STATUS_OK);

  /* Full physical ring and production binary frame size/checksum. */
  area_bytes = sizeof(storage);
  assert(nvm_trace_log_format() == NVM_STATUS_OK);
  assert(nvm_trace_log_get_header(&h) == NVM_STATUS_OK && h.record_capacity == 6301);
  for (uint32_t i = 0; i < h.record_capacity + 3; ++i)
  {
    sample(&rec, i % 1000, i, 0);
    assert(nvm_trace_log_append_cached(&h, &rec, 0) == NVM_STATUS_OK);
  }
  assert(nvm_trace_log_commit_header(&h) == NVM_STATUS_OK);
  save_dump(argv[1], "capacity.raw", true);
  check_path_staging(1U, 0U);
  check_path_staging(1U, F413_TRACE_COMPACT_USABLE_RECORDS);
  check_path_staging(F413_TRACE_LOG_PATH_PREPARE_PERIOD_MS, 0U);
  check_path_staging(F413_TRACE_LOG_PATH_PREPARE_PERIOD_MS,
                     F413_TRACE_COMPACT_USABLE_RECORDS);
  assert(nvm_trace_ring_capacity() == 6301 && nvm_trace_path_capacity() == 9428);
  /* Start with a full v6 ring, then reopen, dump and replace a long run. */
  full_path(8317, 8317);
  save_dump(argv[1], "path.raw", true);
  save_dump(argv[1], "path.csv", false);
  full_path(0, 8317); /* empty session must keep the prior snapshot */
  check_round_trip();
  full_path(9430, 9428);
  full_path(6301, 6301);
  full_path(6302, 6302);
  check_interrupted_path();
  capture(3, 1000, 4);
  capture(4, 2000, 2);
  assert(nvm_trace_log_open(&h) == NVM_STATUS_OK && h.total_records == 6);
  assert(nvm_trace_log_read_latest(5, &rec) == NVM_STATUS_OK && rec.op_mode == 3);
  assert(nvm_trace_log_read_latest(0, &rec) == NVM_STATUS_OK && rec.op_mode == 4);
  check_yaw_pair(argv[1]);
  puts("PASS: trace retention, auto capture, blank/corrupt/reboot/wrap/I/O and full dumps");
  return 0;
}

void f413_strobe_sync(void) {}
