#include "robot_internal.h"

#include <math.h>

/* ---------------- Parameters ---------------- */
#define LYAP_PI 3.14159265f
#define LYAP_ZETA 0.69f
#define LYAP_WN_RAD_S 1.13f
#define LYAP_TUNING_SPEED_MPS 0.25f

/* e3 estimator: update only after sufficient travel: ds_min = 12 mm */
#define LYAP_DS_MIN_M 0.012f

/* Sliding window for the wR estimator: N = 8 */
#define LYAP_WR_WINDOW 8U

/* Limit |d*wR/vR| to keep e3* < pi/2 */
#define LYAP_SIN_E3_STAR_MAX 0.99f

/* Minimum Vr used to calculate gain k1 (avoids division by zero) [m/s] */
#define LYAP_VREF_MIN_MPS 0.05f

/* Saturation limit for w [rad/s] to protect the actuators */
#define LYAP_OMEGA_MAX_RAD_S 4.0f

/* ---------------- State ---------------- */
#define LYAP_WIN_SIZE (LYAP_WR_WINDOW + 1U)

typedef struct
{
  bool initialized;
  float time;          /* elapsed time since reset [s] */
  float thetaC;        /* accumulated robot heading from encoders [rad] */
  float sinceDs;       /* accumulated distance since the previous e3 update [m] */
  float refE2;         /* e2 at the previous e3 update [m] */
  float refThetaC;     /* thetaC at the previous e3 update [rad] */
  float refTime;       /* time of the previous e3 update [s] */
  float e3;            /* estimated e3 [rad] */
  float sinE3;         /* estimated sin(e3) */
  float omegaRefRaw;   /* unfiltered (6.20), diagnostics only */
  float omegaRef;      /* reference actually used by the controller [rad/s] */
  bool omegaRefReady;  /* true once the curvature window produces a sample */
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
  lyap.omegaRef    = 0.0f;
  lyap.omegaRefReady = false;
  lyap.head        = 0U;
  lyap.count       = 0U;
}

/* A finite saturated command must never conceal invalid arithmetic. */
static float Lyap_Invalid(void)
{
  LineLyapunov_Reset();
  return NAN;
}

/* Add phi_k and t_k to the window and update wR using (6.20). */
static void Lyap_PushPhi(float phi, float tBar)
{
  lyap.phi[lyap.head] = phi;
  lyap.tBar[lyap.head] = tBar;
  lyap.head = (uint8_t)((lyap.head + 1U) % LYAP_WIN_SIZE);
  if (lyap.count < LYAP_WIN_SIZE)
  {
    ++lyap.count;
  }
  if (lyap.count < LYAP_WIN_SIZE)
  {
    return; /* fewer than N + 1 samples: keep wR = 0 */
  }

  /* Full window: head points to the oldest sample (k - N), head - 1 to the newest (k). */
  uint8_t oldest = lyap.head;
  uint8_t newest = (uint8_t)((lyap.head + LYAP_WIN_SIZE - 1U) % LYAP_WIN_SIZE);
  float dt = lyap.tBar[newest] - lyap.tBar[oldest];
  if (dt > 1.0e-4f)
  {
    lyap.omegaRefRaw = (lyap.phi[newest] - lyap.phi[oldest]) / dt;
    lyap.omegaRefReady = true;
  }
}

/*
 * errorMeters  : e2 from the line sensor [m] (same sign as the PD controller)
 * speedRefMps  : reference linear velocity vR [m/s] (baseSpeed in main.c)
 * leftRpm/rightRpm : measured wheel speeds [rpm] (from Motor_ReadSpeed)
 * periodSeconds: control period [s]
 * Returns w [rad/s].
 */
float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef)
{
  if (!isfinite(errorMeters) || !isfinite(speedRefMps) || speedRefMps < 0.0f ||
      !isfinite(leftRpm) || !isfinite(rightRpm) ||
      !isfinite(periodSeconds) || periodSeconds <= 0.0f ||
      !isfinite(initialOmegaRef))
  {
    return Lyap_Invalid();
  }

  float vRef = speedRefMps > LYAP_VREF_MIN_MPS ? speedRefMps : LYAP_VREF_MIN_MPS;
  const float wheelCircumference = LYAP_PI * WHEEL_DIAMETER_M;
  float vLeft = leftRpm * wheelCircumference / 60.0f;   /* m/s */
  float vRight = rightRpm * wheelCircumference / 60.0f; /* m/s */

  /* ds = r(dthR + dthL)/2, dthC = r(dthR - dthL)/b, integrated from wheel rpm */
  float ds = 0.5f * (vLeft + vRight) * periodSeconds;
  float dThetaC = (vRight - vLeft) / WHEEL_SPACING_M * periodSeconds;

  if (!isfinite(ds) || !isfinite(dThetaC))
  {
    return Lyap_Invalid();
  }

  if (!lyap.initialized)
  {
    /* First sample after reset: set references; e3 and wR are not yet available. */
    lyap.initialized = true;
    lyap.refE2 = errorMeters;
    lyap.refThetaC = 0.0f;
    lyap.refTime = 0.0f;
  }
  else
  {
    lyap.time += periodSeconds;
    lyap.thetaC += dThetaC;
    lyap.sinceDs += ds;
  }

  if (!isfinite(lyap.time) || !isfinite(lyap.thetaC) || !isfinite(lyap.sinceDs))
  {
    return Lyap_Invalid();
  }

  /* update e3 only after the robot has traveled >= 12 mm */
  if (lyap.sinceDs >= LYAP_DS_MIN_M)
  {
    float dE2 = errorMeters - lyap.refE2;
    float dTheta = lyap.thetaC - lyap.refThetaC;
    float sinE3 = (dE2 + LINE_SENSOR_D_M * dTheta) / lyap.sinceDs;
    if (!isfinite(sinE3))
    {
      return Lyap_Invalid();
    }
    sinE3 = Lyap_Clamp(sinE3, -1.0f, 1.0f);
    lyap.sinE3 = sinE3;
    lyap.e3 = asinf(sinE3);

    /* phi = average thetaC over the segment + e3; t is the segment midpoint time */
    float phi = 0.5f * (lyap.thetaC + lyap.refThetaC) + lyap.e3;
    float tBar = 0.5f * (lyap.time + lyap.refTime);
    if (!isfinite(phi) || !isfinite(tBar))
    {
      return Lyap_Invalid();
    }
    Lyap_PushPhi(phi, tBar);

    lyap.refE2 = errorMeters;
    lyap.refThetaC = lyap.thetaC;
    lyap.refTime = lyap.time;
    lyap.sinceDs = 0.0f;
  }

  /* Keep the feedforward and e3* consistent with the same admissible
     equilibrium. Previously only asin's argument was limited, while an
     impossible raw omegaRef could still dominate the yaw command. */
  if (!isfinite(lyap.omegaRefRaw))
  {
    return Lyap_Invalid();
  }
  float maxOmegaRef = LYAP_SIN_E3_STAR_MAX * vRef / LINE_SENSOR_D_M;
  /* A fork supplies signed curvature only until the first real window
     estimate. The regular follower supplies zero and keeps its old behavior. */
  lyap.omegaRef = Lyap_Clamp(lyap.omegaRefReady ? lyap.omegaRefRaw :
                             initialOmegaRef, -maxOmegaRef, maxOmegaRef);
  float sinE3Star = LINE_SENSOR_D_M * lyap.omegaRef / vRef;
  if (!isfinite(sinE3Star))
  {
    return Lyap_Invalid();
  }
  sinE3Star = Lyap_Clamp(sinE3Star,
                        -LYAP_SIN_E3_STAR_MAX, LYAP_SIN_E3_STAR_MAX);
  float e3Star = asinf(sinE3Star);

  /* gains based on the current vR */
  float wn = LYAP_WN_RAD_S * fminf(1.0f, vRef / LYAP_TUNING_SPEED_MPS);
  float k1 = (wn * wn) / (vRef * vRef);
  float k2 = 2.0f * LYAP_ZETA * wn;

  float omega = lyap.omegaRef +
                k1 * vRef * (errorMeters - LINE_SENSOR_D_M * (lyap.e3 - e3Star)) +
                k2 * (lyap.sinE3 - sinE3Star);

  if (!isfinite(omega))
  {
    return Lyap_Invalid();
  }
  return Lyap_Clamp(omega, -LYAP_OMEGA_MAX_RAD_S, LYAP_OMEGA_MAX_RAD_S);
}

float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds)
{
  return LineLyapunov_UpdateWithInitialOmegaRef(errorMeters, speedRefMps,
                                                leftRpm, rightRpm,
                                                periodSeconds, 0.0f);
}

/* Optional accessors for logging/tuning */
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
