#include "robot_internal.h"

#include <math.h>

/* ---------------- Parameters ---------------- */
#define LYAP_PI 3.14159265f
#define LYAP_ZETA 0.69f
#define LYAP_TP_S 1.1f

/* Update the e3 estimator only after at least 12 mm of forward travel, rather than every tick. */
#define LYAP_DS_MIN_M 0.012f

/* omega_R window: N=1 requires two phi samples; subtract the older sample from the newer. */
#define LYAP_WR_WINDOW 1U

/* First-order low-pass filter after the curvature window, Section 6.2.2 (6.20). */
#define LYAP_WR_FILTER_TAU_S 0.2f

/* Limit |d*wR/vR| to keep e3* < pi/2. */
#define LYAP_SIN_E3_STAR_MAX 0.99f

/* Minimum Vr used to calculate gain k1 (avoid division by zero) [m/s]. */
#define LYAP_VREF_MIN_MPS 0.05f

/* Saturate w [rad/s] to protect the actuators. */
#define LYAP_OMEGA_MAX_RAD_S 4.0f

/* ---------------- State ---------------- */
/* Normal tracking: main calls LineLyapunov_Update -> Lyap_Update.
 * Follow Lyap_Update and Lyap_PushPhi for estimation/control details.
 * Three distinct omega values: omegaRefRaw is the unfiltered estimate; omegaRef is the
 * reference used in the law; omega is the yaw-rate output returned to main for wheel allocation.
 */
#define LYAP_WIN_SIZE (LYAP_WR_WINDOW + 1U)

typedef struct
{
  bool initialized;
  float time;          /* Elapsed time since reset [s]. */
  float thetaC;        /* Robot heading accumulated from encoders [rad]. */
  float sinceDs;       /* Travel accumulated since the previous e3 update [m]. */
  float refE2;         /* e2 at the previous e3 update [m]. */
  float refThetaC;     /* thetaC at the previous e3 update [rad]. */
  float refTime;       /* Time of the previous e3 update [s]. */
  float e3;            /* Estimated e3 [rad]. */
  float sinE3;         /* Estimated sin(e3). */
  float omegaRefRaw;   /* Unfiltered value from (6.20), for diagnostics only. */
  float omegaRefFiltered; /* Low-pass state before applying the equilibrium limit [rad/s]. */
  float omegaRef;      /* Actual reference used by the controller [rad/s]. */
  bool omegaRefReady;  /* True once the curvature window produces a sample. */
  float phi[LYAP_WIN_SIZE];
  float tBar[LYAP_WIN_SIZE];
  uint8_t head;
  uint8_t count;
} LyapState;

static LyapState lyap;

static float Lyap_Clamp(float x, float lo, float hi)
{
  return x < lo ? lo : (x > hi ? hi : x);
}

void LineLyapunov_Reset(void)
{
  lyap.initialized = false;
  lyap.time        = 0.0f;
  lyap.thetaC      = 0.0f;
  lyap.sinceDs     = 0.0f;
  lyap.refE2       = 0.0f;
  lyap.refThetaC   = 0.0f;
  lyap.refTime     = 0.0f;
  lyap.e3          = 0.0f;
  lyap.sinE3       = 0.0f;
  lyap.omegaRefRaw = 0.0f;
  lyap.omegaRefFiltered = 0.0f;
  lyap.omegaRef    = 0.0f;
  lyap.omegaRefReady = false;
  lyap.head        = 0U;
  lyap.count       = 0U;
}

/* A finite saturated command must not hide an invalid calculation. */
static float Lyap_Invalid(void)
{
  LineLyapunov_Reset();
  return NAN;
}

/* Add phi_k and t_k to the window, then update wR using (6.20). */
static void Lyap_PushPhi(float phi, float tBar, float periodSeconds)
{
  /* ----- WR1. Store phi and the segment midpoint time; currently requires two samples ----- */
  lyap.phi[lyap.head] = phi;
  lyap.tBar[lyap.head] = tBar;
  lyap.head = (uint8_t)((lyap.head + 1U) % LYAP_WIN_SIZE);

  if (lyap.count < LYAP_WIN_SIZE)
  {
    ++lyap.count;
  }
  if (lyap.count < LYAP_WIN_SIZE)
  {
    return; /* Fewer than two samples: retain the initial reference. */
  }

  /* Full window: head points to the oldest sample (k - 1), head - 1 to the newest (k). */
  uint8_t oldest = lyap.head;
  uint8_t newest = (uint8_t)((lyap.head + LYAP_WIN_SIZE - 1U) % LYAP_WIN_SIZE);
  float dt = lyap.tBar[newest] - lyap.tBar[oldest];

  if (dt > 1.0e-4f)
  {
    /* ----- WR2. Raw reference angular rate = change in phi / elapsed time ----- */
    lyap.omegaRefRaw = (lyap.phi[newest] - lyap.phi[oldest]) / dt;

    /* ----- WR3. Low-pass: update only on a new phi sample, using the control-cycle dt ----- */
    lyap.omegaRefFiltered += (periodSeconds / LYAP_WR_FILTER_TAU_S) *
                             (lyap.omegaRefRaw - lyap.omegaRefFiltered);
    lyap.omegaRefReady = true;
  }
}

/*
 * errorMeters  : line-sensor e2 [m], with the same sign as the PD controller.
 * speedRefMps  : reference linear speed vR [m/s] (baseSpeed in main.c).
 * leftRpm/rightRpm : measured wheel speeds [rpm] (from Motor_ReadSpeed).
 * periodSeconds: controller sampling time [s].
 * Returns w [rad/s].
 */
static float Lyap_Update(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef,
                                             bool holdOmegaRef)
{
  /* ----- 1. Validate inputs; on failure, clear history and return NAN, not a false finite command ----- */
  if (!isfinite(LYAP_TP_S) || LYAP_TP_S <= 0.0f ||
      !isfinite(errorMeters) || !isfinite(speedRefMps) || speedRefMps < 0.0f ||
      !isfinite(leftRpm) || !isfinite(rightRpm) ||
      !isfinite(periodSeconds) || periodSeconds <= 0.0f ||
      !isfinite(initialOmegaRef))
  {
    return Lyap_Invalid();
  }

  /* ----- 2. Convert encoder RPM to m/s; floor vRef at 0.05 m/s for the equations ----- */
  float vRef = speedRefMps > LYAP_VREF_MIN_MPS ? speedRefMps : LYAP_VREF_MIN_MPS;
  const float wheelCircumference = LYAP_PI * WHEEL_DIAMETER_M;
  float vLeft = leftRpm * wheelCircumference / 60.0f;   /* m/s */
  float vRight = rightRpm * wheelCircumference / 60.0f; /* m/s */

  /* ----- Forward travel and heading change during the last cycle ----- */
  /* ----- ds = r(dthR + dthL)/2, dthC = r(dthR - dthL)/b ----- */
  float ds = 0.5f * (vLeft + vRight) * periodSeconds;
  float dThetaC = (vRight - vLeft) / WHEEL_SPACING_M * periodSeconds;

  if (!isfinite(ds) || !isfinite(dThetaC))
  {
    return Lyap_Invalid();
  }

  /* ----- 3. Initialize references on the first sample; then accumulate time, heading, and travel ----- */
  if (!lyap.initialized)
  {
    /* First sample after reset: set references; e3 and wR are not available yet. */
    lyap.initialized = true;
    lyap.refE2 = errorMeters;
    lyap.refThetaC = 0.0f;
    lyap.refTime = 0.0f;
  }
  else
  {
    /* Accumulate time, heading, and travel since the previous e3 update. */
    lyap.time += periodSeconds;
    lyap.thetaC += dThetaC;
    lyap.sinceDs += ds;
  }

  if (!isfinite(lyap.time) || !isfinite(lyap.thetaC) || !isfinite(lyap.sinceDs))
  {
    return Lyap_Invalid();
  }

  /* Initialize from the branch reference while waiting for sufficient samples, so that
     the first estimate transitions from that reference. Normal tracking starts from zero. */
  float maxOmegaRef = LYAP_SIN_E3_STAR_MAX * vRef / LINE_SENSOR_D_M;
  if (!lyap.omegaRefReady)
  {
    lyap.omegaRefFiltered = Lyap_Clamp(initialOmegaRef,
                                      -maxOmegaRef, maxOmegaRef);
  }

  /* ----- 4. Re-estimate e3 only after 12 mm of forward travel ----- */
  if (lyap.sinceDs >= LYAP_DS_MIN_M)
  {
    float dE2 = errorMeters - lyap.refE2;
    float dTheta = lyap.thetaC - lyap.refThetaC;

    /* ----- sin(e3) = (change in e2 + d x robot heading change) / forward travel. ----- */
    float sinE3 = (dE2 + LINE_SENSOR_D_M * dTheta) / lyap.sinceDs;
    if (!isfinite(sinE3))
    {
      return Lyap_Invalid();
    }
    sinE3 = Lyap_Clamp(sinE3, -1.0f, 1.0f); // Keep the asin argument valid.
    lyap.sinE3 = sinE3;

    /* e3 = asin(sin(e3)); clamp the argument to [-1, 1] against noise. */
    lyap.e3 = asinf(sinE3);

    /* phi = mean thetaC over the segment + e3; t is the segment midpoint time. */
    float phi = 0.5f * (lyap.thetaC + lyap.refThetaC) + lyap.e3;
    float tBar = 0.5f * (lyap.time + lyap.refTime);
    if (!isfinite(phi) || !isfinite(tBar))
    {
      return Lyap_Invalid();
    }
    /* ----- 5. Estimate and filter omega_R from phi/time; see WR1..WR3 in the helper ----- */
    Lyap_PushPhi(phi, tBar, periodSeconds);

    /* Commit segment references; accumulate the next 12 mm segment from here. */
    lyap.refE2 = errorMeters;
    lyap.refThetaC = lyap.thetaC;
    lyap.refTime = lyap.time;
    lyap.sinceDs = 0.0f;
  }

  if (!isfinite(lyap.omegaRefRaw) || !isfinite(lyap.omegaRefFiltered))
  {
    return Lyap_Invalid();
  }

  /* ----- 6. Select and limit the applied omega_R; normal tracking uses omegaRefFiltered ----- */
  lyap.omegaRef = Lyap_Clamp(holdOmegaRef ? initialOmegaRef : lyap.omegaRefFiltered,
                             -maxOmegaRef, maxOmegaRef);
  /* ----- 7. Calculate equilibrium heading e3*: sin(e3*) = d x omega_R / vRef ----- */
  float sinE3Star = LINE_SENSOR_D_M * lyap.omegaRef / vRef;
  if (!isfinite(sinE3Star))
  {
    return Lyap_Invalid();
  }
  sinE3Star = Lyap_Clamp(sinE3Star,
                        -LYAP_SIN_E3_STAR_MAX, LYAP_SIN_E3_STAR_MAX);
  float e3Star = asinf(sinE3Star);

  /* ----- 8. Calculate gains k1/k2 from damping ratio, peak time, and reference speed ----- */
  const float wn = LYAP_PI / (LYAP_TP_S * sqrtf(1.0f - LYAP_ZETA * LYAP_ZETA));
  float k1 = (wn * wn) / (vRef * vRef);
  float k2 = 2.0f * LYAP_ZETA * wn;

  /* ----- 9. Lyapunov law: yaw reference plus position-error and heading-error corrections ----- */
  float omega = lyap.omegaRef +
                k1 * vRef * (errorMeters - LINE_SENSOR_D_M * (lyap.e3 - e3Star)) +
                k2 * (lyap.sinE3 - sinE3Star);

  if (!isfinite(omega))
  {
    return Lyap_Invalid();
  }
  /* ----- 10. Limit yaw-rate command to +/-4 rad/s; main also enforces wheel capability limits ----- */
  return Lyap_Clamp(omega, -LYAP_OMEGA_MAX_RAD_S, LYAP_OMEGA_MAX_RAD_S);
}

/* Use the initial reference before estimates are available, then use the filtered reference state. */
float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef)
{
  return Lyap_Update(errorMeters, speedRefMps, leftRpm, rightRpm,
                     periodSeconds, initialOmegaRef, false);
}

/* Branch tracking: hold the supplied reference while updating the estimator separately. */
float LineLyapunov_UpdateWithFixedOmegaRef(float errorMeters,
                                           float speedRefMps,
                                           float leftRpm, float rightRpm,
                                           float periodSeconds,
                                           float fixedOmegaRef)
{
  return Lyap_Update(errorMeters, speedRefMps, leftRpm, rightRpm,
                     periodSeconds, fixedOmegaRef, true);
}

/* NORMAL LINE-FOLLOWING ENTRY: initial reference is zero and is not held fixed. */
float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds)
{
  return LineLyapunov_UpdateWithInitialOmegaRef(errorMeters, speedRefMps,
                                                leftRpm, rightRpm,
                                                periodSeconds, 0.0f);
}

/* Optional value accessors for logging/tuning. */
float LineLyapunov_GetE3(void)
{
  return lyap.e3;
}

float LineLyapunov_GetOmegaRef(void)
{
  return lyap.omegaRef;
}

bool LineLyapunov_HasOmegaRefEstimate(void)
{
  return lyap.omegaRefReady;
}

float LineLyapunov_GetOmegaRefRaw(void)
{
  return lyap.omegaRefRaw;
}
