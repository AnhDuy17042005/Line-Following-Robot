#include "robot_internal.h"

#include <math.h>

/* ---------------- Tham số ---------------- */
#define LYAP_PI 3.14159265f
#define LYAP_ZETA 0.69f
#define LYAP_TP_S 1.1f

/* Estimator e3: chỉ cập nhật khi đã di chuyển đủ quãng đường*/
#define LYAP_DS_MIN_M 0.012f

/* Cửa sổ trượt cho estimator wR: N */
#define LYAP_WR_WINDOW 1U

/* Bộ lọc low-pass bậc nhất sau cửa sổ curvature, Mục 6.2.2 (6.20). */
#define LYAP_WR_FILTER_TAU_S 0.2f

/* Giới hạn |d*wR/vR| để giữ e3* < pi/2 */
#define LYAP_SIN_E3_STAR_MAX 0.99f

/* Vr nhỏ nhất dùng để tính gain k1 (tránh chia cho 0) [m/s] */
#define LYAP_VREF_MIN_MPS 0.05f

/* Giới hạn saturation cho w [rad/s] để bảo vệ cơ cấu chấp hành */
#define LYAP_OMEGA_MAX_RAD_S 4.0f

/* ---------------- Trạng thái ---------------- */
#define LYAP_WIN_SIZE (LYAP_WR_WINDOW + 1U)

typedef struct
{
  bool initialized;
  float time;          /* thời gian đã trôi qua kể từ reset [s] */
  float thetaC;        /* góc hướng robot tích lũy từ encoder [rad] */
  float sinceDs;       /* quãng đường tích lũy kể từ lần cập nhật e3 trước [m] */
  float refE2;         /* e2 tại lần cập nhật e3 trước [m] */
  float refThetaC;     /* thetaC tại lần cập nhật e3 trước [rad] */
  float refTime;       /* thời điểm cập nhật e3 trước [s] */
  float e3;            /* e3 ước lượng [rad] */
  float sinE3;         /* sin(e3) ước lượng */
  float omegaRefRaw;   /* giá trị chưa lọc theo (6.20), chỉ dùng để chẩn đoán */
  float omegaRefFiltered; /* trạng thái low-pass trước khi áp dụng giới hạn cân bằng [rad/s] */
  float omegaRef;      /* reference thực tế được controller sử dụng [rad/s] */
  bool omegaRefReady;  /* bằng true khi cửa sổ curvature đã tạo ra một mẫu */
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

/* Lệnh hữu hạn sau saturation không được che giấu phép tính không hợp lệ. */
static float Lyap_Invalid(void)
{
  LineLyapunov_Reset();
  return NAN;
}

/* Thêm phi_k và t_k vào cửa sổ rồi cập nhật wR theo (6.20). */
static void Lyap_PushPhi(float phi, float tBar, float periodSeconds)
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
    return; /* chưa đủ N + 1 mẫu: giữ reference khởi động */
  }

  /* Cửa sổ đầy: head trỏ tới mẫu cũ nhất (k - N), head - 1 trỏ tới mẫu mới nhất (k). */
  uint8_t oldest = lyap.head;
  uint8_t newest = (uint8_t)((lyap.head + LYAP_WIN_SIZE - 1U) % LYAP_WIN_SIZE);
  float dt = lyap.tBar[newest] - lyap.tBar[oldest];
  if (dt > 1.0e-4f)
  {
    lyap.omegaRefRaw = (lyap.phi[newest] - lyap.phi[oldest]) / dt;
    /* Ts là sampling time của controller, không phải độ dài cửa sổ hay thời gian đoạn đường.
       Không có mẫu e3/phi mới thì không cập nhật bộ lọc, theo quy định trong (6.20). */
    lyap.omegaRefFiltered += (periodSeconds / LYAP_WR_FILTER_TAU_S) *
                             (lyap.omegaRefRaw - lyap.omegaRefFiltered);
    lyap.omegaRefReady = true;
  }
}

/*
 * errorMeters  : e2 từ line sensor [m] (cùng dấu với PD controller)
 * speedRefMps  : vận tốc tuyến tính reference vR [m/s] (baseSpeed trong main.c)
 * leftRpm/rightRpm : vận tốc bánh xe đo được [rpm] (từ Motor_ReadSpeed)
 * periodSeconds: sampling time của controller [s]
 * Trả về w [rad/s].
 */
static float Lyap_Update(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef,
                                             bool holdOmegaRef)
{
  if (!isfinite(LYAP_TP_S) || LYAP_TP_S <= 0.0f ||
      !isfinite(errorMeters) || !isfinite(speedRefMps) || speedRefMps < 0.0f ||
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

  /* ds = r(dthR + dthL)/2, dthC = r(dthR - dthL)/b, tích phân từ RPM bánh xe */
  float ds = 0.5f * (vLeft + vRight) * periodSeconds;
  float dThetaC = (vRight - vLeft) / WHEEL_SPACING_M * periodSeconds;

  if (!isfinite(ds) || !isfinite(dThetaC))
  {
    return Lyap_Invalid();
  }

  if (!lyap.initialized)
  {
    /* Mẫu đầu tiên sau reset: đặt các reference; chưa có e3 và wR. */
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

  /* Khởi tạo từ reference của nhánh rẽ trong giai đoạn chờ đủ mẫu để giá trị
     ước lượng đầu tiên chuyển tiếp từ reference đó. Bám line thông thường bắt đầu từ 0. */
  float maxOmegaRef = LYAP_SIN_E3_STAR_MAX * vRef / LINE_SENSOR_D_M;
  if (!lyap.omegaRefReady)
  {
    lyap.omegaRefFiltered = Lyap_Clamp(initialOmegaRef,
                                      -maxOmegaRef, maxOmegaRef);
  }

  /* chỉ cập nhật e3 sau khi robot đã di chuyển >= 12 mm */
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

    /* phi = thetaC trung bình trên đoạn đường + e3; t là thời điểm giữa đoạn đường */
    float phi = 0.5f * (lyap.thetaC + lyap.refThetaC) + lyap.e3;
    float tBar = 0.5f * (lyap.time + lyap.refTime);
    if (!isfinite(phi) || !isfinite(tBar))
    {
      return Lyap_Invalid();
    }
    Lyap_PushPhi(phi, tBar, periodSeconds);

    lyap.refE2 = errorMeters;
    lyap.refThetaC = lyap.thetaC;
    lyap.refTime = lyap.time;
    lyap.sinceDs = 0.0f;
  }

  /* Giữ feedforward và e3* nhất quán với cùng một trạng thái cân bằng khả thi.
     Trước đây chỉ đối số của asin bị giới hạn, trong khi omegaRef thô không
     khả thi vẫn có thể chi phối lệnh yaw. */
  if (!isfinite(lyap.omegaRefRaw) || !isfinite(lyap.omegaRefFiltered))
  {
    return Lyap_Invalid();
  }
  /* Khi bắt nhánh, reference do tuyến đường quyết định. Vẫn cập nhật e3 và
     curvature estimator ở trên, nhưng không dùng curvature quá độ của cặp
     mắt bên để thay reference trước khi T3 bắt line ổn định. Cùng reference
     được dùng cho cả feedforward và e3*, giữ nguyên luật Lyapunov bên dưới. */
  lyap.omegaRef = Lyap_Clamp(holdOmegaRef ? initialOmegaRef : lyap.omegaRefFiltered,
                             -maxOmegaRef, maxOmegaRef);
  float sinE3Star = LINE_SENSOR_D_M * lyap.omegaRef / vRef;
  if (!isfinite(sinE3Star))
  {
    return Lyap_Invalid();
  }
  sinE3Star = Lyap_Clamp(sinE3Star,
                        -LYAP_SIN_E3_STAR_MAX, LYAP_SIN_E3_STAR_MAX);
  float e3Star = asinf(sinE3Star);

  /* Tần số tự nhiên tính từ peak time, Mục 6.2.5 của report. */
  const float wn = LYAP_PI / (LYAP_TP_S * sqrtf(1.0f - LYAP_ZETA * LYAP_ZETA));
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

float LineLyapunov_UpdateWithInitialOmegaRef(float errorMeters,
                                             float speedRefMps,
                                             float leftRpm, float rightRpm,
                                             float periodSeconds,
                                             float initialOmegaRef)
{
  return Lyap_Update(errorMeters, speedRefMps, leftRpm, rightRpm,
                     periodSeconds, initialOmegaRef, false);
}

float LineLyapunov_UpdateWithFixedOmegaRef(float errorMeters,
                                           float speedRefMps,
                                           float leftRpm, float rightRpm,
                                           float periodSeconds,
                                           float fixedOmegaRef)
{
  return Lyap_Update(errorMeters, speedRefMps, leftRpm, rightRpm,
                     periodSeconds, fixedOmegaRef, true);
}

float LineLyapunov_Update(float errorMeters, float speedRefMps,
                          float leftRpm, float rightRpm, float periodSeconds)
{
  return LineLyapunov_UpdateWithInitialOmegaRef(errorMeters, speedRefMps,
                                                leftRpm, rightRpm,
                                                periodSeconds, 0.0f);
}

/* Các hàm đọc giá trị tùy chọn phục vụ logging/tuning */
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
