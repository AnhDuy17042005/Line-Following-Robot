/* Use fake I/O and actual orchestration, independent of loading-marker sample count. */
#define main existing_robot_test_main
#include "test_robot.c"
#undef main

static void read_color_after(uint32_t elapsedMs)
{
  now += elapsedMs;
  Robot_ReadColorTask();
  drain_uart();
}

static void start_color_test(void)
{
  setup();
  process.phase = READ_COLOR;
  process.phaseStartedMs = now;
  measuredLeft = measuredRight = 0.0f;
  sampleData = (ColorSensorSample){.red=30, .green=54, .blue=62, .clear=148};
  sampleColor = COLOR_SENSOR_NONE;
}

int main(void)
{
  start_color_test();
  unsigned messages = txCount;
  for (unsigned i=1U; i<=10U; ++i)
  {
    read_color_after(COLOR_SAMPLE_INTERVAL_MS);
    assert(txCount == messages + i); /* Report every NONE sample, without a once-per-second limit. */
    assert(strstr(tx, "COLOR DETECT ERROR: NOT RED/BLUE; R=30 G=54 B=62 CLEAR=148; RETRY"));
    assert(process.phase == READ_COLOR && stopped && motorCalls == 0U);
    assert(process.colorSampleValid && process.colorStreak == 0U);
  }

  /* Distinguish NOT_READY and communication errors from classification failures. */
  messages = txCount;
  colorReadResult = COLOR_SENSOR_NOT_READY;
  read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  assert(txCount == messages);
  colorReadResult = COLOR_SENSOR_DATA_READ_ERROR;
  read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  assert(txCount == messages + 1U && strstr(tx, "COLOR READ ERROR status=9; streak reset"));
  assert(!process.colorSampleValid);
  colorReadResult = COLOR_SENSOR_STATUS_READ_ERROR;
  read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  assert(strstr(tx, "COLOR READ ERROR status=8; streak reset"));
  colorReadResult = COLOR_SENSOR_OK;
  sampleColor = COLOR_SENSOR_RED;
  read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  assert(process.colorStreak == 1U);
  sampleColor = COLOR_SENSOR_NONE;
  read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  assert(process.colorStreak == 0U);

  /* A valid color before the deadline still requires all 10 samples before resuming. */
  sampleColor = COLOR_SENSOR_BLUE;
  for (unsigned i=1U; i<=COLOR_CONFIRM_SAMPLES; ++i)
  {
    read_color_after(COLOR_SAMPLE_INTERVAL_MS);
    assert(process.colorStreak == i);
    assert(process.phase == (i<COLOR_CONFIRM_SAMPLES ? READ_COLOR : RUN_TO_FORK));
    assert(stopped && motorCalls == 0U && !process.colorTimedOut);
  }
  assert(process.cargoColor == COLOR_SENSOR_BLUE);

  /* Timeout exactly at the deadline, even before the next scheduled reading or during sensor failure. */
  const ColorSensorStatus modes[] = {
    COLOR_SENSOR_OK, COLOR_SENSOR_NOT_READY, COLOR_SENSOR_DATA_READ_ERROR
  };
  for (unsigned i=0U; i<sizeof(modes)/sizeof(modes[0]); ++i)
  {
    start_color_test();
    colorReadResult = modes[i];
    read_color_after(COLOR_READ_TIMEOUT_MS - 1U);
    assert(!process.colorTimedOut);
    unsigned readsBeforeTimeout = colorReads;
    read_color_after(1U);
    assert(process.colorTimedOut && stopped && process.phase == READ_COLOR);
    assert(colorReads == readsBeforeTimeout);
    assert(strstr(tx, "COLOR TIMEOUT 20S; MOVE ROBOT TO START; POWER CYCLE CONTROL TO RESTART"));
    assert(process.cargoColor == COLOR_SENSOR_NONE && process.colorStreak == 0U);
    messages = txCount;
    sampleColor = COLOR_SENSOR_BLUE;
    colorReadResult = COLOR_SENSOR_OK;
    read_color_after(5000U);
    assert(txCount == messages && colorReads == readsBeforeTimeout);
    for (unsigned k=0U; k<20U; ++k) tick();
    assert(process.colorTimedOut && process.phase == READ_COLOR && stopped && motorCalls == 0U);
    assert(strstr(lastControlFrame, "COLOR_TMO"));
  }

  /* Nine valid samples must not extend the deadline while waiting for the tenth. */
  start_color_test();
  sampleColor = COLOR_SENSOR_RED;
  for (unsigned i=1U; i<COLOR_CONFIRM_SAMPLES; ++i)
    read_color_after(COLOR_SAMPLE_INTERVAL_MS);
  read_color_after(COLOR_READ_TIMEOUT_MS - now);
  assert(process.colorTimedOut && process.cargoColor == COLOR_SENSOR_NONE);

  /* The deadline is independent of uptime and works across millisecond-counter wraparound. */
  start_color_test();
  now = UINT32_MAX - 1000U;
  process.phaseStartedMs = now;
  process.lastColorSampleMs = now;
  read_color_after(COLOR_READ_TIMEOUT_MS - 1U);
  assert(!process.colorTimedOut);
  read_color_after(1U);
  assert(process.colorTimedOut && strstr(tx, "COLOR TIMEOUT"));

  /* Reinitialization clears the timeout latch and restores the first mission with no cargo color. */
  assert(Robot_Init());
  assert(!process.colorTimedOut && process.phase == RUN_TO_LOAD && stopped);
  assert(process.cargoColor == COLOR_SENSOR_NONE && !process.distanceStarted);
  puts("PASS: continuous color errors, 20s timeout, locked stop, recovery and timer wrap");
  return 0;
}
