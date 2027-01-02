/*
 * The blackbox.
 *
 * A log is a thing you only look at after something has gone wrong, which is
 * the worst time to discover that it recorded the wrong thing, lost the part
 * that mattered, or prints in units nobody can read. So: the ring keeps the
 * newest data, the dump is oldest-first, the header names the units, and one
 * record's exact line is pinned.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "ak_log.h"
#include "ak_flashlog.h"
#include "tests.h"

/* Big enough for a full ring: a truncated capture would silently shorten the
 * line count this test checks. */
static char   captured[49152];
static size_t captured_len;

static int capture_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int written = vsnprintf(captured + captured_len,
                            sizeof captured - captured_len, fmt, ap);
    va_end(ap);
    if (written > 0 && captured_len + (size_t)written < sizeof captured) {
        captured_len += (size_t)written;
    }
    return written;
}

static int capture_has(const char *needle)
{
    return strstr(captured, needle) != 0;
}

/*
 * A ring that outlives a reset is a ring full of somebody else's data until it
 * has been checked. Every one of these is a way that goes wrong: RAM that was
 * never a log, a ring from a build with a different record layout, a ring from
 * a build with a different capacity, and a header that survived while the
 * counters next to it did not.
 */
static void test_resume(void)
{
    static ak_log_t kept;
    static ak_log_t fresh;
    ak_log_record_t record;

    /* A ring with records in it, as the previous run would have left it. */
    ak_log_init(&kept);
    for (int i = 0; i < 5; i++) {
        memset(&record, 0, sizeof record);
        record.time_ms = (uint32_t)(1000 + i);
        record.state = 1;
        ak_log_push(&kept, &record);
    }

    expect("a ring that was a log resumes with its records",
           ak_log_resume(&kept) == 1 && kept.count == 5 &&
           ak_log_get(&kept, 0, &record) && record.time_ms == 1000);

    /* Zeroed memory - a board that has just had its first power-on, or a host
     * process starting. This is the common case and it must not become a log
     * with a plausible-looking count. */
    memset(&fresh, 0, sizeof fresh);
    expect("memory that was never a log starts empty",
           ak_log_resume(&fresh) == 0 && fresh.count == 0 &&
           fresh.written == 0);

    /* A ring from a build whose records were laid out differently. */
    ak_log_init(&fresh);
    fresh.version = (uint16_t)(AK_LOG_VERSION + 1u);
    expect("a ring from another layout is thrown away",
           ak_log_resume(&fresh) == 0 && fresh.version == AK_LOG_VERSION);

    /* A ring built for a different capacity: this is the ESP32's ring read by
     * the F405's build, or either read after somebody changed the option. */
    ak_log_init(&fresh);
    fresh.capacity = (uint16_t)(AK_LOG_CAPACITY - 1u);
    expect("a ring built for another capacity is thrown away",
           ak_log_resume(&fresh) == 0 && fresh.capacity == AK_LOG_CAPACITY);

    /* A header that survived but a counter that did not: a ring pointing past
     * the end of its own array is a ring that would be read out of bounds. */
    ak_log_init(&fresh);
    fresh.head = (uint16_t)(AK_LOG_CAPACITY + 7u);
    expect("a ring pointing past its own array is thrown away",
           ak_log_resume(&fresh) == 0 && fresh.head == 0);

    ak_log_init(&fresh);
    fresh.count = (uint16_t)(AK_LOG_CAPACITY + 1u);
    expect("and so is one claiming more records than it holds",
           ak_log_resume(&fresh) == 0 && fresh.count == 0);

    /* What survives is dumped: a log nobody can read is not evidence. */
    captured_len = 0;
    captured[0] = '\0';
    ak_log_dump(&kept, capture_printf);
    expect("and the resumed records dump like any others",
           capture_has("# aerialkit blackbox, 5 records") &&
           capture_has("1000,") && capture_has("1004,"));
}

static int capture_count_lines(void)
{
    int lines = 0;
    for (const char *p = captured; *p != '\0'; p++) {
        if (*p == '\n') {
            lines++;
        }
    }
    return lines;
}

static ak_log_record_t record_at(uint32_t time_ms, int16_t roll_gyro,
                                 uint8_t motor)
{
    ak_log_record_t record;
    memset(&record, 0, sizeof record);
    record.time_ms = time_ms;
    record.gyro[0] = roll_gyro;
    record.motor[0] = motor;
    record.state = 1;
    record.flags = AK_LOG_RC_LIVE | AK_LOG_IMU_VALID;
    return record;
}

static void test_ring(void)
{
    ak_log_t log;
    ak_log_init(&log);

    captured[0] = '\0';
    captured_len = 0;
    ak_log_dump(&log, capture_printf);
    /* Eight lines of header and nothing else: the record count, the sampling,
     * the five comment lines naming what is in a record, and the column line. */
    expect("an empty log dumps its header and nothing else",
           capture_has("time_ms,gyro_x") &&
               capture_has("gyro_* is the driver's reading") &&
               capture_has("gyro_fx,gyro_fy,gyro_fz") &&
               capture_has("setpoint_roll,setpoint_pitch,setpoint_yaw,"
                           "p_roll,p_pitch,p_yaw,i_roll,i_pitch,i_yaw,"
                           "d_roll,d_pitch,d_yaw,vbat_mv,"
                           "sup_state,sup_reason,shadow_roll,shadow_pitch,"
                           "shadow_yaw\n") &&
               capture_has("P + I - D is the torque before its clamp") &&
               capture_has("sup_state is the supervisor's") &&
               capture_count_lines() == 8);

    /* Fill it past capacity: the newest data has to survive, because that is
     * the data you want after something went wrong. */
    for (uint32_t i = 0; i < AK_LOG_CAPACITY + 10u; i++) {
        ak_log_record_t record = record_at(1000u + i, (int16_t)i, 0);
        ak_log_push(&log, &record);
    }
    expect("the ring holds its capacity", log.count == AK_LOG_CAPACITY);
    expect("and counts what it overwrote", log.overwritten == 10u);
    expect("and counts everything it was given",
           log.written == AK_LOG_CAPACITY + 10u);

    captured[0] = '\0';
    captured_len = 0;
    ak_log_dump(&log, capture_printf);
    expect("the dump says it starts part way through",
           capture_has("overwritten, so this starts part way through"));
    expect("and writes one line per record",
           capture_count_lines() == (int)AK_LOG_CAPACITY + 8);

    /* Oldest first means the first record printed is the one 10 pushes ago. */
    char first[64];
    snprintf(first, sizeof first, "\n%u,", 1010u);
    expect("the oldest surviving record is the first line",
           capture_has(first));
}

static void test_units(void)
{
    ak_log_t log;
    ak_log_init(&log);
    ak_log_set_decimation(&log, 4);

    ak_log_record_t record = record_at(12345u, -1234, 254u);
    record.accel[2] = 1000;     /* 1.000 g */
    record.attitude[0] = -455;  /* -45.5 degrees */
    record.stick[1] = 500;      /* half pitch */
    record.torque[2] = -7;      /* -7 percent */
    /* And the filter's own columns, which are the ones a reader judges the
     * chain by: what the controller flew on, and where the notches had put
     * themselves. Roll has one engaged at 220 Hz, pitch has two at 300, yaw
     * has none - and none means zero here because a bypassed slot filters
     * nothing, not because the number was missing. */
    record.gyro_filtered[0] = -1200;
    record.gyro_filtered[1] = 9;
    record.gyro_filtered[2] = 34;
    record.notch_hz[0] = 220;
    record.notch_hz[1] = 300;
    record.notch_hz[2] = 0;
    record.notch_engaged[0] = 1;
    record.notch_engaged[1] = 2;
    /* And the controller's columns (log version 4): a sample timestamp past
     * 2^31 so a signed print would show it, a setpoint of -250.5 dps, and
     * P/I/D terms at both saturations and at zero, so a wrong sign, a wrong
     * width or a column out of order each changes the line. */
    record.time_us = 3000000123u;
    record.rate_setpoint[0] = -2505;
    record.rate_setpoint[1] = 0;
    record.rate_setpoint[2] = 77;
    record.pid_p[0] = 127;
    record.pid_p[1] = -3;
    record.pid_i[0] = -127;
    record.pid_i[2] = 12;
    record.pid_d[1] = 5;
    record.vbat_mv = 12600u;
    record.flags |= AK_LOG_ANGLE_MODE | AK_LOG_VBAT_VALID;
    /* And version 5's: a supervisor tripped (2) for a NaN (reason 1), and a
     * shadow whose answer was valid, at a saturation, zero and a middle. */
    record.supervisor = AK_LOG_SUP_PACK(2u, 1u);
    record.shadow_torque[0] = -100;
    record.shadow_torque[1] = 0;
    record.shadow_torque[2] = 55;
    record.flags |= AK_LOG_SHADOW | AK_LOG_SHADOW_VALID;
    ak_log_push(&log, &record);

    captured[0] = '\0';
    captured_len = 0;
    ak_log_dump(&log, capture_printf);

    expect("the header names the units",
           capture_has("gyro 0.1 dps") && capture_has("accel 0.001 g"));
    expect("and says how often it sampled", capture_has("every 4 loop"));
    expect("a record prints its exact values",
           capture_has("12345,-1234,0,0,0,0,1000,-455,0,0,0,0,500,0,0,0,0,"
                       "-7,254,0,0,0,1,219,0,0,"
                       "-1200,9,34,220,300,0,1,2,0,"
                       "3000000123,-2505,0,77,127,-3,0,-127,0,12,0,5,0,"
                       "12600,2,1,-100,0,55\n"));

    ak_log_reset(&log);
    captured[0] = '\0';
    captured_len = 0;
    ak_log_dump(&log, capture_printf);
    expect("resetting empties it", log.count == 0 && log.written == 0 &&
           !capture_has("12345"));
}

static void test_wire_records(void)
{
    ak_log_t log;
    ak_log_init(&log);

    for (uint32_t i = 0; i < 5; i++) {
        ak_log_record_t record = record_at(100u + i, (int16_t)(i * 10), (uint8_t)i);
        ak_log_push(&log, &record);
    }

    /* Index 0 is the oldest, which is what makes a streaming reader's life
     * simple: it starts at zero and walks up. */
    ak_log_record_t got;
    expect("index 0 is the oldest record",
           ak_log_get(&log, 0, &got) == 1 && got.time_ms == 100 &&
           got.gyro[0] == 0);
    expect("and the last index is the newest",
           ak_log_get(&log, 4, &got) == 1 && got.time_ms == 104);
    expect("an index past the end is refused", ak_log_get(&log, 5, &got) == 0);

    /* After a wrap, index 0 must still be the oldest *surviving* record. */
    ak_log_init(&log);
    for (uint32_t i = 0; i < AK_LOG_CAPACITY + 3u; i++) {
        ak_log_record_t record = record_at(i, 0, 0);
        ak_log_push(&log, &record);
    }
    expect("after a wrap, index 0 is the oldest the ring still holds",
           ak_log_get(&log, 0, &got) == 1 && got.time_ms == 3u);
    expect("and the last index is still the newest",
           ak_log_get(&log, AK_LOG_CAPACITY - 1u, &got) == 1 &&
           got.time_ms == AK_LOG_CAPACITY + 2u);

    /* The wire encoding is fixed width, explicitly little-endian, and the same
     * size whatever the compiler thinks about padding. */
    ak_log_record_t record = record_at(0x01020304u, -2, 7u);
    record.accel[1] = 1000;
    record.stick[2] = -1000;
    record.torque[0] = -50;
    record.state = 2;
    record.flags = 3;

    uint8_t wire[AK_LOG_WIRE_BYTES];
    expect("the record encodes to a fixed size",
           ak_log_encode_record(&record, wire, sizeof wire) == AK_LOG_WIRE_BYTES);
    expect("time is little-endian",
           wire[0] == 0x04 && wire[1] == 0x03 && wire[2] == 0x02 && wire[3] == 0x01);
    expect("a negative gyro is two's complement",
           wire[4] == 0xFE && wire[5] == 0xFF);
    expect("fields land where the layout says",
           wire[12] == 0xE8 && wire[13] == 0x03 &&   /* accel y = 1000  */
           wire[30] == 0x18 && wire[31] == 0xFC &&   /* stick yaw = -1000 */
           wire[34] == 0xCE);                        /* torque roll = -50 */
    /* And the two fields this record grew last: the yaw (0.1 deg) after the
     * roll and pitch, and the height above the take-off reference after that,
     * which is where a landing is read from. */
    {
        ak_log_record_t angled = record_at(0u, 0, 0);
        uint8_t angled_wire[AK_LOG_WIRE_BYTES];
        int16_t yaw = -450;   /* -45.0 deg */
        int32_t alt = 123456; /* 123.456 m up */
        int32_t lat = 521234567;   /* 52.1234567 deg */
        int32_t lon = -1224194300; /* -122.4194300 deg */

        angled.yaw = yaw;
        angled.alt_mm = alt;
        angled.lat_e7 = lat;
        angled.lon_e7 = lon;
        (void)ak_log_encode_record(&angled, angled_wire, sizeof angled_wire);
        expect("and the yaw and the height are at the offsets the layout says",
               angled_wire[20] == 0x3E && angled_wire[21] == 0xFE &&
               angled_wire[22] == 0x40 && angled_wire[23] == 0xE2 &&
               angled_wire[24] == 0x01 && angled_wire[25] == 0x00);
        /* And the position, which is the last thing the record grew: the two
         * numbers that say where the aircraft was, in the module's own 1e-7
         * degrees, signed and little-endian like everything else here. */
        expect("and the position is after the state and the flags",
               angled_wire[43] == 0x87 && angled_wire[44] == 0x68 &&
               angled_wire[45] == 0x11 && angled_wire[46] == 0x1F &&
               angled_wire[47] == 0x04 && angled_wire[48] == 0x47 &&
               angled_wire[49] == 0x08 && angled_wire[50] == 0xB7);
    }
    expect("and the state and flags are where the layout puts them",
           wire[41] == 2 && wire[42] == 3);
    expect("a buffer that is too small is refused",
           ak_log_encode_record(&record, wire, 8) == 0);
}

/* --- the log in flash ------------------------------------------------------
 *
 * A store the test owns: two small sectors of ordinary memory, erased to all
 * ones and programmed word by word, which is exactly what the part does and
 * exactly what the F405 board hands to the log for real. Small on purpose -
 * two sectors of four slots is enough to make the log fill a sector, stop, be
 * given room, wrap, and be read back in order, and it is quick enough to do it
 * several times over. The same code runs against the real region and the
 * modelled controller in tests/test_arch.c.
 */

#define FAKE_SECTOR_BYTES 448u /* 32-byte header + 4 slots of 104 */
#define FAKE_SECTORS 2u

static uint8_t fake_flash[FAKE_SECTORS][FAKE_SECTOR_BYTES];

/* The part this stands in for is one flat region with sectors inside it, so
 * the accesses below go through a byte pointer into the whole array rather
 * than through `fake_flash[0][offset]`: indexing the *first row* at an offset
 * past the row is out of bounds of that sub-array even though the bytes are
 * there in the object, and the sanitizer run named it three times in this
 * file. */
static uint8_t *const fake_bytes = &fake_flash[0][0];

static uint32_t fake_read(uint32_t address)
{
    uint32_t offset = address - (uint32_t)(uintptr_t)fake_bytes;
    uint32_t word = 0u;

    if ((offset + 4u) > sizeof fake_flash) {
        return 0xFFFFFFFFu; /* outside the part, which is the same as erased */
    }
    for (unsigned i = 0u; i < 4u; i++) {
        word |= (uint32_t)fake_bytes[offset + i] << (8u * i);
    }
    return word;
}

static int fake_erase(unsigned index)
{
    if (index >= FAKE_SECTORS) {
        return -1;
    }
    memset(fake_flash[index], 0xFF, FAKE_SECTOR_BYTES);
    return 0;
}

/* Word by word, and only into erased words: a test double that lets a log
 * rewrite a word would let a bug through that the part would refuse. */
static int fake_write(uint32_t address, const void *bytes, unsigned len)
{
    const uint8_t *source = bytes;
    uint32_t offset = address - (uint32_t)(uintptr_t)fake_bytes;

    /* The part programs whole words, so a write whose last word would hang off
     * the end of the region is refused rather than half done - and the rounding
     * is the check, because `offset + len` equal to the end is a write of one,
     * two or three bytes that this model has no word for. */
    if ((offset + ((len + 3u) & ~3u)) > sizeof fake_flash) {
        return -1;
    }
    for (unsigned i = 0u; i < len; i += 4u) {
        for (unsigned byte = 0u; byte < 4u; byte++) {
            uint8_t *cell = &fake_bytes[offset + i + byte];
            uint8_t wanted = source[i + byte];

            if (*cell != 0xFFu && *cell != wanted) {
                return -1; /* the part would raise an error here */
            }
            *cell = (uint8_t)(*cell & wanted);
        }
    }
    return 0;
}

/* The addresses are the array's own, so they are set at run time rather than
 * in an initialiser: a pointer to a static object is not a constant
 * expression, and pretending otherwise is how a test stops being portable. */
static ak_flashlog_region_t fake_regions[FAKE_SECTORS];

static void fake_setup(void)
{
    for (unsigned i = 0u; i < FAKE_SECTORS; i++) {
        fake_regions[i].base = (uint32_t)(uintptr_t)&fake_flash[i][0];
        fake_regions[i].bytes = FAKE_SECTOR_BYTES;
    }
}

static const ak_flashlog_store_t fake_store = {
    .regions = fake_regions,
    .count = FAKE_SECTORS,
    .read = fake_read,
    .read_block = 0, /* filled in by the block-read test below */
    .erase = fake_erase,
    .write = fake_write,
};

/* The store the tests hand to the log. `resume` takes it as an argument rather
 * than calling the board, which is what lets the whole ring run here and what
 * keeps this file out of the way of the board's own store. */
static ak_flashlog_store_t store = fake_store;

/* Every flash test starts from a part that has been erased: the point of the
 * log is that it finds what is there, so what is there has to be known. */
static void fake_start(void)
{
    fake_setup();
    store = fake_store;
    for (unsigned i = 0u; i < FAKE_SECTORS; i++) {
        fake_erase(i);
    }
}

static ak_log_record_t flash_record(uint32_t time_ms, uint8_t state)
{
    ak_log_record_t record;

    memset(&record, 0, sizeof record);
    record.time_ms = time_ms;
    record.state = state;
    record.motor[0] = (uint8_t)(time_ms & 0xFFu);
    return record;
}

/* The column line a reader matches its fields against, and how many fields it
 * names. A header that names fewer columns than its rows carry is a log that
 * reads as the wrong numbers under the right names: the flash dump named
 * twenty-four over rows of thirty-five, and nothing failed, because the only
 * thing that would have was a client reading a flash CSV. */
static const char *column_line(void)
{
    const char *line = strstr(captured, "\ntime_ms,");
    return line == NULL ? "" : line + 1;
}

static int field_count(const char *line)
{
    int fields = 0;
    for (const char *p = line; *p != '\0' && *p != '\n'; p++) {
        if (*p == ',') {
            fields++;
        }
    }
    return fields == 0 ? 0 : fields + 1;
}

static void test_columns(void)
{
    ak_log_t log;
    ak_log_init(&log);

    ak_log_record_t record = record_at(7u, -3, 4u);
    record.gyro_filtered[0] = 1;
    record.notch_hz[1] = 250;
    record.notch_engaged[2] = 1;
    ak_log_push(&log, &record);

    captured[0] = '\0';
    captured_len = 0;
    ak_log_dump(&log, capture_printf);

    /* The header line alone, which is what each check below says it compares.
     * `column_line()` points at the column line and runs on through the rows,
     * so copying it whole would compare the data as well - and a mismatch in a
     * row would then be reported as a mismatch in the header. Copied out, not
     * pointed at, because the capture buffer is reused for the flash dump
     * below and a pointer into it would be a pointer at nothing. */
    char ring[512];
    char row[512];
    const char *line = column_line();
    const char *eol = strchr(line, '\n');
    const size_t header_len = eol == NULL ? strlen(line) : (size_t)(eol - line);
    snprintf(ring, sizeof ring, "%.*s", (int)header_len, line);
    snprintf(row, sizeof row, "%s", eol == NULL ? "" : eol + 1);
    expect("the ring's header names every field its rows carry",
           field_count(ring) == field_count(row));

    /* And the flash dump's header is that same line, character for character,
     * because both dumps now write it through one function. This is the whole
     * reason for that function: when they were two copies, one of them was
     * stale, and a client that recognises a CSV by its column line would take
     * the flash one for a different file - or, worse, for this one. */
    ak_flashlog_t flash;
    fake_start();
    expect("a flash log resumes on an erased board",
           ak_flashlog_resume(&flash, &store) == AK_FLASHLOG_OK);
    expect("and takes a record",
           ak_flashlog_push(&flash, &record) == AK_FLASHLOG_OK);

    captured[0] = '\0';
    captured_len = 0;
    expect("the flash dump writes the record it holds",
           ak_flashlog_dump(&flash, capture_printf) == 1u);
    char flash_header[512];
    const char *fline = column_line();
    const char *feol = strchr(fline, '\n');
    snprintf(flash_header, sizeof flash_header, "%.*s",
             (int)(feol == NULL ? strlen(fline) : (size_t)(feol - fline)),
             fline);
    expect("and its header is the ring's, column for column",
           strcmp(flash_header, ring) == 0);
    expect("so the flash rows can be read against it too",
           field_count(fline) == field_count(row));
}

static void test_flash_round_trip(void)
{
    /* The decoder has to be the encoder's inverse, field for field: the log in
     * flash is written with one and read with the other, and a disagreement
     * between them is a log of plausible nonsense. */
    ak_log_record_t original = record_at(0x01020304u, -2, 7u);
    original.accel[2] = -1000;
    original.attitude[1] = 1234;
    original.stick[3] = 1000;
    original.torque[2] = -100;
    original.motor[3] = 254u;
    original.state = 3;
    original.flags = 3;
    original.time_us = 0xF1E2D3C4u;
    original.rate_setpoint[0] = -32767;
    original.rate_setpoint[2] = 32767;
    original.pid_p[0] = -127;
    original.pid_i[1] = 127;
    original.pid_d[2] = -1;
    original.vbat_mv = 0xBEEFu;
    original.supervisor = AK_LOG_SUP_PACK(2u, 7u);
    original.shadow_torque[0] = -128;
    original.shadow_torque[1] = 127;
    original.shadow_torque[2] = -5;

    uint8_t wire[AK_LOG_WIRE_BYTES];
    ak_log_record_t decoded;

    expect("a record encodes to the wire size",
           ak_log_encode_record(&original, wire, sizeof wire) ==
               AK_LOG_WIRE_BYTES);
    expect("and decodes back to the same record",
           ak_log_decode_record(wire, sizeof wire, &decoded) == 1 &&
               decoded.time_ms == original.time_ms &&
               decoded.gyro[0] == original.gyro[0] &&
               decoded.accel[2] == original.accel[2] &&
               decoded.attitude[1] == original.attitude[1] &&
               decoded.stick[3] == original.stick[3] &&
               decoded.torque[2] == original.torque[2] &&
               decoded.motor[3] == original.motor[3] &&
               decoded.state == original.state &&
               decoded.flags == original.flags &&
               decoded.time_us == original.time_us &&
               decoded.rate_setpoint[0] == original.rate_setpoint[0] &&
               decoded.rate_setpoint[2] == original.rate_setpoint[2] &&
               decoded.pid_p[0] == original.pid_p[0] &&
               decoded.pid_i[1] == original.pid_i[1] &&
               decoded.pid_d[2] == original.pid_d[2] &&
               decoded.vbat_mv == original.vbat_mv &&
               decoded.supervisor == original.supervisor &&
               AK_LOG_SUP_STATE(decoded.supervisor) == 2u &&
               AK_LOG_SUP_REASON(decoded.supervisor) == 7u &&
               decoded.shadow_torque[0] == -128 &&
               decoded.shadow_torque[1] == 127 &&
               decoded.shadow_torque[2] == -5);
    /* And version 4's record is a prefix of version 5's: a client that stops
     * reading at 87 bytes reads every field it knows. */
    {
        ak_log_record_t v4 = original;
        uint8_t v4_wire[AK_LOG_WIRE_BYTES];
        v4.supervisor = 0u;
        v4.shadow_torque[0] = v4.shadow_torque[1] = v4.shadow_torque[2] = 0;
        (void)ak_log_encode_record(&v4, v4_wire, sizeof v4_wire);
        expect("the first 87 bytes are version 4's record, unmoved",
               AK_LOG_WIRE_BYTES_V4 == 87u && AK_LOG_WIRE_BYTES == 91u &&
                   memcmp(wire, v4_wire, AK_LOG_WIRE_BYTES_V4) == 0 &&
                   wire[87] == original.supervisor &&
                   (int8_t)wire[88] == -128 && (int8_t)wire[90] == -5);
    }
    /* And version 3's record is a prefix of version 4's, byte for byte: a
     * client that stops reading at 66 bytes reads the fields it knows. */
    {
        ak_log_record_t older = original;
        uint8_t v3_wire[AK_LOG_WIRE_BYTES];
        older.time_us = 0u;
        older.rate_setpoint[0] = 0;
        older.rate_setpoint[2] = 0;
        older.pid_p[0] = 0;
        older.pid_i[1] = 0;
        older.pid_d[2] = 0;
        older.vbat_mv = 0u;
        older.supervisor = 0u;
        older.shadow_torque[0] = older.shadow_torque[1] = older.shadow_torque[2] = 0;
        (void)ak_log_encode_record(&older, v3_wire, sizeof v3_wire);
        expect("the first 66 bytes are version 3's record, unmoved",
               AK_LOG_WIRE_BYTES_V3 == 66u &&
                   memcmp(wire, v3_wire, AK_LOG_WIRE_BYTES_V3) == 0);
    }
    expect("a buffer too short to hold one is refused",
           ak_log_decode_record(wire, AK_LOG_WIRE_BYTES - 1u, &decoded) == 0);
}

static void test_flash_ring(void)
{
    ak_flashlog_t log;

    fake_start();
    expect("an erased part is a fresh log, not an error",
           ak_flashlog_resume(&log, &store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 0u);
    expect("and it knows how much room it has",
           log.slots == 4u && log.sector == 0u);

    /* Four slots: a sector exactly full, and the fifth record has to go into
     * the second sector - which is erased here, so it just carries on. */
    for (uint32_t i = 0u; i < 4u; i++) {
        ak_log_record_t record = flash_record(1000u + i, 1u);
        expect("a record goes into the flash log",
               ak_flashlog_push(&log, &record) == AK_FLASHLOG_OK);
    }
    expect("and the count follows", ak_flashlog_count(&log) == 4u);
    expect("the first sector holds exactly its slots",
           log.sector == 0u && log.slot == 4u);

    ak_log_record_t record = flash_record(2000u, 2u);
    expect("the next record moves into the second sector",
           ak_flashlog_push(&log, &record) == AK_FLASHLOG_OK &&
               log.sector == 1u && log.slot == 1u);

    /* Now the second sector fills, and behind it is the *first* one, which
     * still holds records - so the log stops until somebody erases it. */
    for (uint32_t i = 0u; i < 3u; i++) {
        record = flash_record(2001u + i, 2u);
        expect("filling the second sector works",
               ak_flashlog_push(&log, &record) == AK_FLASHLOG_OK);
    }
    record = flash_record(3000u, 1u);
    expect("a full ring stops instead of erasing in flight",
           ak_flashlog_push(&log, &record) == AK_FLASHLOG_NEEDS_ERASE);
    expect("and it will not erase while it is flying",
           ak_flashlog_service(&log, 0) == AK_FLASHLOG_NEEDS_ERASE);
    expect("but on the ground it takes the sector it needs",
           ak_flashlog_service(&log, 1) == AK_FLASHLOG_OK &&
               ak_flashlog_push(&log, &record) == AK_FLASHLOG_OK &&
               log.sector == 0u && log.slot == 1u);
    /* Eight records went in; the sector that was erased held four of them, so
     * five are left. That subtraction is the whole cost of a ring over
     * sectors, and getting it wrong is how a log claims to hold data it threw
     * away. */
    expect("the count drops what the erase took with it",
           ak_flashlog_count(&log) == 5u);

    /* And a reader that has just booted finds it all: the sectors in sequence
     * order, the oldest record first, whatever order they sit in the region. */
    ak_flashlog_t resumed;
    expect("a resumed log finds every record",
           ak_flashlog_resume(&resumed, &store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 5u);
    expect("and carries on where it stopped",
           resumed.sector == 0u && resumed.slot == 1u);

    captured[0] = '\0';
    captured_len = 0;
    expect("the dump writes every record it found",
           ak_flashlog_dump(&resumed, capture_printf) == 5u);
    expect("with the oldest first",
           capture_has("# aerialkit blackbox (flash), 5 records in 2 sectors") &&
               capture_has("2000,") && capture_has("3000,"));
    expect("and the records are the ones that were written",
           capture_has("2002,"));

    /* The same records the other way: by index, without reading the ones
     * before, which is what a protocol client pulling a log does. The two
     * have to agree - a dump and a record-at that disagree would mean one of
     * them is lying about the order. */
    ak_log_record_t got;
    expect("a record can be read by index",
           ak_flashlog_record_at(&resumed, 0u, &got) == 1 &&
               got.time_ms == 2000u);
    expect("in the same order the dump uses",
           ak_flashlog_record_at(&resumed, 4u, &got) == 1 &&
               got.time_ms == 3000u);
    expect("and the last one is the count minus one",
           ak_flashlog_record_at(&resumed, ak_flashlog_count(&resumed) - 1u,
                                 &got) == 1 &&
               got.time_ms == 3000u);
    expect("an index past the end is nothing",
           ak_flashlog_record_at(&resumed, ak_flashlog_count(&resumed), &got) ==
               0);
}

/* A sector holding somebody else's bytes - a previous firmware's image - was
 * never part of the log, so erasing it takes nothing out of the count. It used
 * to subtract every non-erased slot it found there, and the count fell below
 * what the log held. */
static void test_flash_foreign_sector(void)
{
    ak_flashlog_t log;

    fake_start();
    memset(fake_flash[1], 0x5A, FAKE_SECTOR_BYTES);
    expect("a part with a foreign sector resumes as an empty log",
           ak_flashlog_resume(&log, &store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 0u);
    for (uint32_t i = 0u; i < 4u; i++) {
        ak_log_record_t record = flash_record(1000u + i, 1u);
        (void)ak_flashlog_push(&log, &record);
    }
    ak_log_record_t record = flash_record(2000u, 1u);
    expect("and stops at the foreign sector rather than writing into it",
           ak_flashlog_push(&log, &record) == AK_FLASHLOG_NEEDS_ERASE);
    expect("erasing it on the ground leaves the count at what the log holds",
           ak_flashlog_service(&log, 1) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 4u);
    expect("and the next record counts on from there",
           ak_flashlog_push(&log, &record) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 5u);
}

static void test_flash_damage(void)
{
    ak_flashlog_t log;
    /* The fifth record is the first slot of the second sector, and that is the
     * one this test tears in half. */
    uint32_t offset = 32u;

    fake_start();
    ak_flashlog_resume(&log, &store);
    for (uint32_t i = 0u; i < 5u; i++) {
        ak_log_record_t record = flash_record(100u + i, 1u);
        (void)ak_flashlog_push(&log, &record);
    }

    /* A slot the power cut in half: the marker word is there and the payload
     * is not. It has to be skipped and counted, not decoded. */
    fake_flash[1][offset + 12u] = 0x00; /* one byte of a payload word, only */
    fake_flash[1][offset + 4u] = 0x00;  /* and the checksum does not match it */

    captured[0] = '\0';
    captured_len = 0;
    ak_flashlog_dump(&log, capture_printf);
    expect("a slot whose checksum fails is skipped and counted",
           capture_has("1 slot skipped - torn or damaged"));

    /* And by index it is *there* and refused: it holds a place in the order,
     * so a reader that skipped it silently would shift every record after it.
     * The count includes it, the record does not come back, and the client
     * counts a hole rather than reading the next record as this one. */
    ak_log_record_t got;
    expect("a torn slot is counted in the log's length",
           ak_flashlog_count(&log) == 5u);
    expect("and refused when that index is asked for",
           ak_flashlog_record_at(&log, 4u, &got) == -1);

    /* A sector header that did not survive: the whole sector goes, and the
     * rest of the log is still readable. */
    fake_start();
    ak_flashlog_resume(&log, &store);
    for (uint32_t i = 0u; i < 5u; i++) {
        ak_log_record_t record = flash_record(100u + i, 1u);
        (void)ak_flashlog_push(&log, &record);
    }
    fake_flash[0][8] ^= 0x01; /* the header's sector number */
    expect("a damaged header takes its sector out of the log",
           ak_flashlog_resume(&log, &store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 1u);

    /* And a part that was somebody else's: a header with the right magic and
     * the wrong version is not this log's, so it is not read and not counted. */
    fake_start();
    ak_flashlog_resume(&log, &store);
    ak_log_record_t record = flash_record(1u, 1u);
    (void)ak_flashlog_push(&log, &record);
    fake_flash[0][4] = 99u; /* version 99, and the checksum with it */
    fake_flash[0][28] ^= 0xFF;
    expect("a log from a different version is ignored, not misread",
           ak_flashlog_resume(&log, &store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 0u);
}

static void test_flash_clear_and_absence(void)
{
    ak_flashlog_t log;

    fake_start();
    ak_flashlog_resume(&log, &store);
    for (uint32_t i = 0u; i < 5u; i++) {
        ak_log_record_t record = flash_record(100u + i, 1u);
        (void)ak_flashlog_push(&log, &record);
    }
    expect("clearing the log empties it",
           ak_flashlog_clear(&log) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 0u);
    expect("and leaves the sectors erased",
           fake_flash[0][0] == 0xFFu && fake_flash[1][0] == 0xFFu);
    ak_log_record_t fresh = flash_record(7u, 1u);
    expect("so the next record starts a new log at the beginning",
           ak_flashlog_push(&log, &fresh) == AK_FLASHLOG_OK &&
               log.sector == 0u && log.slot == 1u);

    /* A board with no flash for this at all: the answer the console prints. */
    store = (ak_flashlog_store_t){ .regions = 0, .count = 0u, .read = 0,
                                   .read_block = 0, .erase = 0, .write = 0 };
    expect("a board with no flash log says so rather than pretending",
           ak_flashlog_resume(&log, &store) == AK_FLASHLOG_NO_STORAGE &&
               ak_flashlog_push(&log, &fresh) == AK_FLASHLOG_NO_STORAGE &&
               ak_flashlog_count(&log) == 0u);
    store = fake_store;
}

/*
 * The same log, read through two transports.
 *
 * The core reads the log a *word* at a time, and that is the right thing on
 * the F405: flash is memory there, so a word is a load. On a chip whose flash
 * is behind a driver it is a transaction per four bytes, and a resume touches
 * about two thousand words - which is why the store may offer read_block, and
 * why this test exists in two halves. The first half is that both paths find
 * the same log; the second is that the block path is actually the cheaper one,
 * because a store whose read_block is never called would pass the first half
 * on its own.
 */
static unsigned fake_read_calls;
static unsigned fake_block_calls;

static uint32_t fake_read_counted(uint32_t address)
{
    fake_read_calls++;
    return fake_read(address);
}

static int fake_read_block_counted(uint32_t address, uint8_t *out,
                                   unsigned len)
{
    uint32_t offset = address - (uint32_t)(uintptr_t)fake_bytes;

    fake_block_calls++;
    if (offset + len > sizeof fake_flash) {
        return -1;
    }
    memcpy(out, &fake_bytes[offset], len);
    return 0;
}

static void test_block_reads(void)
{
    ak_flashlog_t filler;
    ak_flashlog_t word_log;
    ak_flashlog_t block_log;
    ak_flashlog_store_t word_store = fake_store;
    ak_flashlog_store_t block_store = fake_store;
    unsigned word_calls;
    unsigned block_calls;
    char name[128];

    word_store.read = fake_read_counted;
    block_store.read = fake_read_counted;
    block_store.read_block = fake_read_block_counted;

    /* Both sectors full, written the ordinary way: what is being compared is
     * how the two transports *read* a log, not how it got written. */
    fake_start();
    (void)ak_flashlog_resume(&filler, &store);
    for (uint32_t i = 0u; i < 8u; i++) {
        ak_log_record_t record = flash_record(2000u + i, 2u);
        (void)ak_flashlog_push(&filler, &record);
    }

    fake_read_calls = 0u;
    fake_block_calls = 0u;
    expect("a full log read a word at a time comes back",
           ak_flashlog_resume(&word_log, &word_store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&word_log) == 8u);
    word_calls = fake_read_calls;

    fake_read_calls = 0u;
    fake_block_calls = 0u;
    expect("and the same log through a store that reads spans",
           ak_flashlog_resume(&block_log, &block_store) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&block_log) == 8u);
    block_calls = fake_block_calls;

    expect("finds the same log - sector, slot, records and torn slots",
           block_log.sector == word_log.sector &&
               block_log.slot == word_log.slot &&
               block_log.records == word_log.records &&
               block_log.torn == word_log.torn &&
               block_log.sequence == word_log.sequence);

    snprintf(name, sizeof name,
             "in %u calls instead of %u - a header or a record at a time",
             block_calls, word_calls);
    expect(name, block_calls > 0u && word_calls > 0u &&
                     block_calls * 4u < word_calls);
}

/*
 * Multi-sector wraparound, power-loss partial record recovery, erase/write
 * failure retries, and full-field binary round-trip checks across both
 * memory-mapped word reads and block reads.
 */
#define MULTI_SECTORS 4u
static uint8_t multi_flash[MULTI_SECTORS][FAKE_SECTOR_BYTES];
static uint8_t *const multi_bytes = &multi_flash[0][0];
static ak_flashlog_region_t multi_regions[MULTI_SECTORS];
static int multi_fail_erase_once;
static int multi_fail_write_once;
static int multi_fail_block_read;

static uint32_t multi_read(uint32_t address)
{
    uint32_t offset = address - (uint32_t)(uintptr_t)multi_bytes;
    uint32_t word = 0u;

    if ((offset + 4u) > sizeof multi_flash) {
        return 0xFFFFFFFFu;
    }
    for (unsigned i = 0u; i < 4u; i++) {
        word |= (uint32_t)multi_bytes[offset + i] << (8u * i);
    }
    return word;
}

static int multi_read_block(uint32_t address, uint8_t *out, unsigned len)
{
    uint32_t offset = address - (uint32_t)(uintptr_t)multi_bytes;

    if (multi_fail_block_read || offset + len > sizeof multi_flash) {
        return -1;
    }
    memcpy(out, &multi_bytes[offset], len);
    return 0;
}

static int multi_erase(unsigned index)
{
    if (index >= MULTI_SECTORS) {
        return -1;
    }
    if (multi_fail_erase_once) {
        multi_fail_erase_once = 0;
        return -1;
    }
    memset(multi_flash[index], 0xFF, FAKE_SECTOR_BYTES);
    return 0;
}

static int multi_write(uint32_t address, const void *bytes, unsigned len)
{
    const uint8_t *source = bytes;
    uint32_t offset = address - (uint32_t)(uintptr_t)multi_bytes;

    if (multi_fail_write_once) {
        multi_fail_write_once = 0;
        return -1;
    }
    if ((offset + ((len + 3u) & ~3u)) > sizeof multi_flash) {
        return -1;
    }
    for (unsigned i = 0u; i < len; i += 4u) {
        for (unsigned byte = 0u; byte < 4u; byte++) {
            uint8_t *cell = &multi_bytes[offset + i + byte];
            uint8_t wanted = source[i + byte];

            if (*cell != 0xFFu && *cell != wanted) {
                return -1;
            }
            *cell = (uint8_t)(*cell & wanted);
        }
    }
    return 0;
}

static void multi_start(ak_flashlog_store_t *out, int with_block_read)
{
    for (unsigned i = 0u; i < MULTI_SECTORS; i++) {
        multi_regions[i].base = (uint32_t)(uintptr_t)&multi_flash[i][0];
        multi_regions[i].bytes = FAKE_SECTOR_BYTES;
        memset(multi_flash[i], 0xFF, FAKE_SECTOR_BYTES);
    }
    multi_fail_erase_once = 0;
    multi_fail_write_once = 0;
    multi_fail_block_read = 0;
    out->regions = multi_regions;
    out->count = MULTI_SECTORS;
    out->read = multi_read;
    out->read_block = with_block_read ? multi_read_block : 0;
    out->erase = multi_erase;
    out->write = multi_write;
}

static void test_flash_multi_wrap_and_recovery(void)
{
    ak_flashlog_store_t mstore;
    ak_flashlog_t log;
    ak_flashlog_t resumed;
    ak_log_record_t got;
    const unsigned slots_per_sector = 4u;
    const unsigned capacity = MULTI_SECTORS * slots_per_sector;

    /* 1. Multi-sector, multi-wraparound: push 3.5 full rings (56 records),
     * erasing on demand only when stopped, verifying resume, record_at, and
     * dump ordering after every sector wrap. */
    multi_start(&mstore, 0);
    expect("4-sector flashlog resumes empty",
           ak_flashlog_resume(&log, &mstore) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 0u);

    uint32_t first_kept = 0u;
    int order_ok = 1;
    int resume_ok = 1;
    for (uint32_t i = 0u; i < 56u; i++) {
        ak_log_record_t rec = flash_record(10000u + i, (uint8_t)(i % 4u));
        rec.yaw = (int16_t)((int)i * 7 - 200);
        rec.alt_mm = (int32_t)i * 100 - 500;
        rec.supervisor = AK_LOG_SUP_PACK((unsigned)(i % 3u), (unsigned)(i % 9u));
        rec.shadow_torque[0] = (int8_t)((int)i - 28);

        int rc = ak_flashlog_push(&log, &rec);
        if (rc == AK_FLASHLOG_NEEDS_ERASE) {
            expect("refuses erase while airborne during multi-wrap",
                   ak_flashlog_service(&log, 0) == AK_FLASHLOG_NEEDS_ERASE);
            expect("erases oldest sector when grounded",
                   ak_flashlog_service(&log, 1) == AK_FLASHLOG_OK);
            first_kept += slots_per_sector;
            rc = ak_flashlog_push(&log, &rec);
        }
        if (rc != AK_FLASHLOG_OK) {
            order_ok = 0;
        }
        if ((i + 1u) % slots_per_sector == 0u) {
            uint32_t expected_count = (i + 1u) - first_kept;
            if (ak_flashlog_resume(&resumed, &mstore) != AK_FLASHLOG_OK ||
                ak_flashlog_count(&resumed) != expected_count ||
                resumed.sector != log.sector ||
                resumed.slot != log.slot ||
                resumed.sequence != log.sequence) {
                resume_ok = 0;
            }
            for (uint32_t k = 0u; k < expected_count; k++) {
                if (ak_flashlog_record_at(&resumed, k, &got) != 1 ||
                    got.time_ms != 10000u + first_kept + k ||
                    got.alt_mm != (int32_t)(first_kept + k) * 100 - 500 ||
                    got.supervisor !=
                        AK_LOG_SUP_PACK((unsigned)((first_kept + k) % 3u),
                                        (unsigned)((first_kept + k) % 9u))) {
                    order_ok = 0;
                }
            }
        }
    }
    expect("multi-wrap writes and record_at stay oldest-first", order_ok);
    expect("resume agrees with live writer after every sector wrap", resume_ok);
    expect("wrapped ring holds full capacity minus erased tail",
           ak_flashlog_count(&log) == capacity && first_kept == 40u);
    captured[0] = '\0';
    captured_len = 0;
    expect("multi-wrap dump emits every surviving record",
           ak_flashlog_dump(&log, capture_printf) == capacity &&
               capture_has("10040,") && capture_has("10055,") &&
               !capture_has("10039,"));

    /* 2. Power-loss partial header write (first word only, rest 0xFF) and
     * partial header with wrong checksum: older sectors survive and resume
     * ignores the torn header. */
    multi_start(&mstore, 0);
    expect("fresh store for header power-loss test",
           ak_flashlog_resume(&log, &mstore) == AK_FLASHLOG_OK);
    for (uint32_t i = 0u; i < 4u; i++) {
        ak_log_record_t rec = flash_record(500u + i, 1u);
        (void)ak_flashlog_push(&log, &rec);
    }
    /* Simulate power cut after writing word 0 (magic) of sector 1 header. */
    uint32_t magic = AK_FLASHLOG_MAGIC;
    memcpy(&multi_flash[1][0], &magic, 4u);
    expect("partial sector header is ignored while prior sector survives",
           ak_flashlog_resume(&resumed, &mstore) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 4u &&
               resumed.sector == 0u && resumed.slot == 4u);
    ak_log_record_t after_hdr = flash_record(600u, 2u);
    expect("next push stops at half-written header until erased",
           ak_flashlog_push(&resumed, &after_hdr) == AK_FLASHLOG_NEEDS_ERASE);
    expect("erasing torn header sector preserves valid count",
           ak_flashlog_service(&resumed, 1) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 4u);
    expect("push after erasing torn header succeeds",
           ak_flashlog_push(&resumed, &after_hdr) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 5u &&
               resumed.sector == 1u && resumed.slot == 1u);

    /* 3. Power-loss partial slot writes in every failure mode:
     * slot 0: magic only (checksum/payload 0xFF)
     * slot 1: magic + checksum, payload truncated half-way
     * slot 2: magic + partial payload, checksum 0xFF
     * slot 3: valid record
     * sector 1 slot 0: non-erased non-magic garbage word
     * sector 1 slot 1: valid record with payload bit-flip
     * sector 1 slot 2: valid record */
    multi_start(&mstore, 0);
    (void)ak_flashlog_resume(&log, &mstore);
    for (uint32_t i = 0u; i < 7u; i++) {
        ak_log_record_t rec = flash_record(700u + i, 1u);
        (void)ak_flashlog_push(&log, &rec);
    }
    /* Slot 0 (sector 0, offset 32): magic only. */
    memset(&multi_flash[0][32u + 4u], 0xFF, AK_FLASHLOG_SLOT_BYTES - 4u);
    /* Slot 1 (sector 0, offset 136): magic + checksum, second half erased. */
    memset(&multi_flash[0][32u + AK_FLASHLOG_SLOT_BYTES + 48u], 0xFF,
           AK_FLASHLOG_SLOT_BYTES - 48u);
    /* Slot 2 (sector 0, offset 240): checksum erased. */
    memset(&multi_flash[0][32u + 2u * AK_FLASHLOG_SLOT_BYTES + 4u], 0xFF, 4u);
    /* Sector 1 slot 0 (offset 32): non-magic garbage word. */
    memset(&multi_flash[1][32u], 0x55, 4u);
    /* Sector 1 slot 1: single bit flip in payload. */
    multi_flash[1][32u + AK_FLASHLOG_SLOT_BYTES + 12u] ^= 0x01u;

    expect("resume counts all 5 torn slots and advances past them",
           ak_flashlog_resume(&resumed, &mstore) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 7u &&
               resumed.torn == 5u &&
               resumed.sector == 1u && resumed.slot == 3u);
    expect("torn slots refuse by index while valid neighbors remain aligned",
           ak_flashlog_record_at(&resumed, 0u, &got) == -1 &&
               ak_flashlog_record_at(&resumed, 1u, &got) == -1 &&
               ak_flashlog_record_at(&resumed, 2u, &got) == -1 &&
               ak_flashlog_record_at(&resumed, 3u, &got) == 1 &&
               got.time_ms == 703u &&
               ak_flashlog_record_at(&resumed, 4u, &got) == -1 &&
               ak_flashlog_record_at(&resumed, 5u, &got) == -1 &&
               ak_flashlog_record_at(&resumed, 6u, &got) == 1 &&
               got.time_ms == 706u);
    ak_log_record_t next_clean = flash_record(707u, 3u);
    expect("subsequent push writes after torn slots without overwriting them",
           ak_flashlog_push(&resumed, &next_clean) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 8u &&
               ak_flashlog_record_at(&resumed, 7u, &got) == 1 &&
               got.time_ms == 707u);
    captured[0] = '\0';
    captured_len = 0;
    expect("dump skips exactly the 5 torn slots and prints the 3 valid ones",
           ak_flashlog_dump(&resumed, capture_printf) == 3u &&
               capture_has("5 slots skipped - torn or damaged") &&
               capture_has("703,") && capture_has("706,") &&
               capture_has("707,") && !capture_has("700,"));

    /* 4. Fill remaining sectors, test erase failure keeps counts and torn
     * count drops by exact sector torn total on successful retry. */
    for (uint32_t i = 8u; i < 16u; i++) {
        ak_log_record_t rec = flash_record(700u + i, 1u);
        expect("filling sectors 2 and 3 succeeds",
               ak_flashlog_push(&resumed, &rec) == AK_FLASHLOG_OK);
    }
    ak_log_record_t wrap_rec = flash_record(900u, 1u);
    expect("wrap triggers needs-erase",
           ak_flashlog_push(&resumed, &wrap_rec) == AK_FLASHLOG_NEEDS_ERASE);
    multi_fail_erase_once = 1;
    expect("failed erase returns write-failed and preserves state",
           ak_flashlog_service(&resumed, 1) == AK_FLASHLOG_WRITE_FAILED &&
               resumed.stopped == 1 &&
               ak_flashlog_count(&resumed) == 16u &&
               resumed.torn == 5u);
    expect("retry erase succeeds and drops sector 0's 3 torn slots",
           ak_flashlog_service(&resumed, 1) == AK_FLASHLOG_OK &&
               resumed.stopped == 0 &&
               ak_flashlog_count(&resumed) == 12u &&
               resumed.torn == 2u);
    multi_fail_write_once = 1;
    expect("failed sector header write leaves log inactive and keeps count",
           ak_flashlog_push(&resumed, &wrap_rec) == AK_FLASHLOG_WRITE_FAILED &&
               ak_flashlog_count(&resumed) == 12u &&
               resumed.active == 0 && resumed.sector == 0u);
    expect("retry push writes sector header and first slot",
           ak_flashlog_push(&resumed, &wrap_rec) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 13u &&
               resumed.active == 1 && resumed.sector == 0u &&
               resumed.slot == 1u);
    ak_log_record_t wrap_rec2 = flash_record(901u, 1u);
    multi_fail_write_once = 1;
    expect("failed slot write does not advance slot or count",
           ak_flashlog_push(&resumed, &wrap_rec2) == AK_FLASHLOG_WRITE_FAILED &&
               ak_flashlog_count(&resumed) == 13u &&
               resumed.sector == 0u && resumed.slot == 1u);
    expect("retry push after slot write failure succeeds",
           ak_flashlog_push(&resumed, &wrap_rec2) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 14u &&
               resumed.sector == 0u && resumed.slot == 2u);

    /* 5. Full-field extreme-limit binary round-trip through both word-read
     * and read_block transports, plus read_block error handling and decode
     * boundary refusals. */
    ak_log_record_t extreme;
    memset(&extreme, 0, sizeof extreme);
    extreme.time_ms = 0xFFFFFFFFu;
    extreme.gyro[0] = INT16_MIN;
    extreme.gyro[1] = INT16_MAX;
    extreme.gyro[2] = -1;
    extreme.accel[0] = INT16_MAX;
    extreme.accel[1] = INT16_MIN;
    extreme.accel[2] = 0;
    extreme.attitude[0] = INT16_MIN;
    extreme.attitude[1] = INT16_MAX;
    extreme.yaw = -1800;
    extreme.alt_mm = INT32_MIN;
    extreme.stick[0] = -1000;
    extreme.stick[1] = 1000;
    extreme.stick[2] = INT16_MIN;
    extreme.stick[3] = INT16_MAX;
    extreme.torque[0] = INT8_MIN;
    extreme.torque[1] = INT8_MAX;
    extreme.torque[2] = 0;
    extreme.motor[0] = 0u;
    extreme.motor[1] = 127u;
    extreme.motor[2] = 254u;
    extreme.motor[3] = 255u;
    extreme.state = 255u;
    extreme.flags = 0xFFu;
    extreme.lat_e7 = INT32_MIN;
    extreme.lon_e7 = INT32_MAX;
    extreme.gyro_filtered[0] = INT16_MAX;
    extreme.gyro_filtered[1] = INT16_MIN;
    extreme.gyro_filtered[2] = 42;
    extreme.notch_hz[0] = 0u;
    extreme.notch_hz[1] = 32768u;
    extreme.notch_hz[2] = 65535u;
    extreme.notch_engaged[0] = 0u;
    extreme.notch_engaged[1] = 5u;
    extreme.notch_engaged[2] = 255u;
    extreme.time_us = 0xFFFFFFFEu;
    extreme.rate_setpoint[0] = INT16_MIN;
    extreme.rate_setpoint[1] = 0;
    extreme.rate_setpoint[2] = INT16_MAX;
    extreme.pid_p[0] = INT8_MIN;
    extreme.pid_p[1] = 0;
    extreme.pid_p[2] = INT8_MAX;
    extreme.pid_i[0] = INT8_MAX;
    extreme.pid_i[1] = INT8_MIN;
    extreme.pid_i[2] = -42;
    extreme.pid_d[0] = -1;
    extreme.pid_d[1] = INT8_MIN;
    extreme.pid_d[2] = INT8_MAX;
    extreme.vbat_mv = 65535u;
    extreme.supervisor = AK_LOG_SUP_PACK(3u, 15u);
    extreme.shadow_torque[0] = INT8_MIN;
    extreme.shadow_torque[1] = INT8_MAX;
    extreme.shadow_torque[2] = -1;

    uint8_t wire[AK_LOG_WIRE_BYTES];
    expect("decode refuses NULL pointers and short lengths",
           ak_log_decode_record(0, AK_LOG_WIRE_BYTES, &got) == 0 &&
               ak_log_decode_record(wire, AK_LOG_WIRE_BYTES, 0) == 0 &&
               ak_log_decode_record(wire, 0u, &got) == 0 &&
               ak_log_decode_record(wire, AK_LOG_WIRE_BYTES - 1u, &got) == 0 &&
               ak_log_encode_record(&extreme, wire, AK_LOG_WIRE_BYTES - 1u) == 0);

    multi_start(&mstore, 1);
    (void)ak_flashlog_resume(&log, &mstore);
    expect("extreme record pushes into flash",
           ak_flashlog_push(&log, &extreme) == AK_FLASHLOG_OK);
    memset(&got, 0, sizeof got);
    expect("extreme record round-trips bit-exactly via read_block",
           ak_flashlog_record_at(&log, 0u, &got) == 1 &&
               memcmp(&got, &extreme, sizeof extreme) == 0);
    mstore.read_block = 0;
    memset(&got, 0, sizeof got);
    expect("extreme record round-trips bit-exactly via word read",
           ak_flashlog_record_at(&log, 0u, &got) == 1 &&
               memcmp(&got, &extreme, sizeof extreme) == 0);

    mstore.read_block = multi_read_block;
    multi_fail_block_read = 1;
    expect("failing read_block reads as erased without crashing",
           ak_flashlog_resume(&resumed, &mstore) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&resumed) == 0u);
    multi_fail_block_read = 0;
}

static int multi_fail_erase_sector1;

static int multi_erase_fail_s1(unsigned index)
{
    if (index == 1u && multi_fail_erase_sector1) {
        return -1;
    }
    return multi_erase(index);
}

static void test_flash_and_log_hardening(void)
{
    ak_flashlog_store_t mstore;
    ak_flashlog_t log;
    ak_flashlog_t resumed;
    ak_log_t ring;
    ak_log_record_t rec = flash_record(42u, 1u);
    ak_log_record_t got;
    uint8_t wire[AK_LOG_WIRE_BYTES];

    /* 1. NULL-pointer guards across flashlog and RAM ring APIs. */
    expect("flashlog guards NULL pointers cleanly",
           ak_flashlog_resume(0, &store) == AK_FLASHLOG_NO_STORAGE &&
               ak_flashlog_push(0, &rec) == AK_FLASHLOG_NO_STORAGE &&
               ak_flashlog_service(0, 1) == AK_FLASHLOG_NO_STORAGE &&
               ak_flashlog_count(0) == 0u &&
               ak_flashlog_record_at(0, 0u, &got) == 0 &&
               ak_flashlog_dump(0, capture_printf) == 0u &&
               ak_flashlog_dump(&log, 0) == 0u &&
               ak_flashlog_clear(0) == AK_FLASHLOG_NO_STORAGE &&
               ak_log_encode_record(0, wire, sizeof wire) == 0u &&
               ak_log_encode_record(&rec, 0, sizeof wire) == 0u);

    ak_log_init(0);
    expect("ram log resume refuses NULL", ak_log_resume(0) == 0);
    ak_log_set_decimation(0, 4u);
    ak_log_push(0, &rec);
    ak_log_reset(0);
    ak_log_write_record(0, capture_printf);
    ak_log_write_record(&rec, 0);
    ak_log_write_header(0);
    ak_log_dump(0, capture_printf);
    expect("ram log get refuses NULL and corrupt ring state",
           ak_log_get(0, 0u, &got) == 0 &&
               ak_log_get(&ring, 0u, 0) == 0);
    memset(&ring, 0, sizeof ring);
    ring.head = AK_LOG_CAPACITY;
    ring.count = 1u;
    expect("corrupt ram ring head is ignored safely by get",
           ak_log_get(&ring, 0u, &got) == 0);
    ak_log_push(&ring, &rec);
    expect("corrupt ram ring head is ignored safely by push",
           ring.written == 0u);
    captured_len = 0;
    captured[0] = '\0';
    ak_log_dump(&ring, capture_printf);
    expect("corrupt ram ring head emits nothing on dump", captured_len == 0u);

    multi_start(&mstore, 0);
    (void)ak_flashlog_resume(&log, &mstore);
    expect("flashlog push refuses NULL record",
           ak_flashlog_push(&log, 0) == AK_FLASHLOG_WRITE_FAILED &&
               ak_flashlog_count(&log) == 0u);

    /* 2. Partial header where word 0 remained erased (0xFFFFFFFF) but later
     * header bytes were programmed must require an erase before writing. */
    multi_flash[0][12] = 0x00u;
    expect("header with erased magic but dirty body demands erase",
           ak_flashlog_push(&log, &rec) == AK_FLASHLOG_NEEDS_ERASE);
    expect("erasing that dirty header lets writing proceed",
           ak_flashlog_service(&log, 1) == AK_FLASHLOG_OK &&
               ak_flashlog_push(&log, &rec) == AK_FLASHLOG_OK &&
               ak_flashlog_count(&log) == 1u);

    /* 3. Sequence rollover from 0xFFFFFFFF skips 0 and orders 1 as newer. */
    multi_start(&mstore, 0);
    (void)ak_flashlog_resume(&log, &mstore);
    log.sequence = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < 4u; i++) {
        ak_log_record_t r = flash_record(100u + i, 1u);
        (void)ak_flashlog_push(&log, &r);
    }
    ak_log_record_t wrapped = flash_record(200u, 2u);
    expect("push wraps sector sequence past UINT32_MAX without writing 0",
           ak_flashlog_push(&log, &wrapped) == AK_FLASHLOG_OK &&
               log.sequence == 1u && log.sector == 1u && log.slot == 1u);
    expect("resume ranks wrapped sequence 1 newer than 0xFFFFFFFF",
           ak_flashlog_resume(&resumed, &mstore) == AK_FLASHLOG_OK &&
               resumed.sequence == 1u && resumed.sector == 1u &&
               ak_flashlog_count(&resumed) == 5u);
    expect("record_at keeps oldest-first order across sequence rollover",
           ak_flashlog_record_at(&resumed, 0u, &got) == 1 &&
               got.time_ms == 100u &&
               ak_flashlog_record_at(&resumed, 4u, &got) == 1 &&
               got.time_ms == 200u);

    /* 4. Partial failure in ak_flashlog_clear rescans surviving flash state. */
    multi_start(&mstore, 0);
    mstore.erase = multi_erase_fail_s1;
    multi_fail_erase_sector1 = 1;
    (void)ak_flashlog_resume(&log, &mstore);
    for (uint32_t i = 0u; i < 5u; i++) {
        ak_log_record_t r = flash_record(300u + i, 1u);
        (void)ak_flashlog_push(&log, &r);
    }
    expect("partial clear failure rescans surviving sectors",
           ak_flashlog_clear(&log) == AK_FLASHLOG_WRITE_FAILED &&
               ak_flashlog_count(&log) == 1u &&
               log.sector == 1u && log.slot == 1u);
    multi_fail_erase_sector1 = 0;

    /* 5. Region smaller than header is treated safely with no OOB read. */
    {
        ak_flashlog_region_t tiny_regions[1] = {
            { .base = (uint32_t)(uintptr_t)&multi_flash[0][0], .bytes = 16u }
        };
        ak_flashlog_store_t tiny_store = {
            .regions = tiny_regions,
            .count = 1u,
            .read = multi_read,
            .read_block = 0,
            .erase = multi_erase,
            .write = multi_write,
        };
        expect("tiny region resumes empty and refuses push",
               ak_flashlog_resume(&log, &tiny_store) == AK_FLASHLOG_OK &&
                   ak_flashlog_count(&log) == 0u &&
                   ak_flashlog_push(&log, &rec) == AK_FLASHLOG_NO_STORAGE);
    }
}

void test_blackbox(void)
{
    test_ring();
    test_units();
    test_columns();
    test_wire_records();
    test_resume();
    test_flash_round_trip();
    test_flash_ring();
    test_block_reads();
    test_flash_foreign_sector();
    test_flash_damage();
    test_flash_clear_and_absence();
    test_flash_multi_wrap_and_recovery();
    test_flash_and_log_hardening();
}
