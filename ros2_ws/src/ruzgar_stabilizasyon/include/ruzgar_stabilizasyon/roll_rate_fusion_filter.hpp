#pragma once

#include <Eigen/Dense>

namespace ruzgar_stabilizasyon
{

/// Kameranin optik eksen etrafindaki (roll) donusunu, gyro (yuksek frekans,
/// dusuk gecikme, ama bias ile zamanla kayan) ve goruntu tabanli donus
/// olcumunu (dusuk frekans, bias'siz ama gurultulu) fuze ederek tahmin eden
/// 2 durumlu Kalman filtresi: [theta (roll aci), bias (gyro bias)].
///
/// Tek basina gyro entegrasyonu zamanla drift eder; tek basina goruntu
/// olcumu gurultulu ve dusuk orankli calisir. Ikisinin fuzyonu (ve bias
/// tahmini) gercek EIS/gimbal sistemlerinde kullanilan standart yontemdir.
class RollRateFusionFilter
{
public:
  RollRateFusionFilter();

  /// IMU'dan gelen roll-eksenindeki acisal hiz (rad/s) ile durumu ileri
  /// oteler. dt: son cagridan/predict'ten gecen sure (s).
  void predict(double gyro_roll_rate_rad_s, double dt);

  /// Goruntu tabanli KUMULATIF donus olcumuyle (node baslangicindan bu
  /// yana, frame-to-frame delta'larin toplami) durumu duzeltir. Filtrenin
  /// kendi durumu da baslangictan beri kumulatif oldugu icin ikisi
  /// doğrudan karsilastirilir. measurement_variance: olcumun gurultu
  /// varyansi (rad^2) - daha gurultulu/az guvenilir karelerde buyutulmeli.
  void update(double vision_cumulative_roll_rad, double measurement_variance);

  /// Filtre baslangicindan bu yana biriken, fuze edilmis roll tahmini (rad).
  double accumulated_roll_rad() const { return theta_since_reference_; }

  double gyro_bias_rad_s() const { return bias_; }

private:
  double theta_since_reference_;  // tahmini roll (baslangictan beri, kumulatif)
  double bias_;                   // tahmini gyro bias (rad/s)
  Eigen::Matrix2d covariance_;
  Eigen::Matrix2d process_noise_;
};

}  // namespace ruzgar_stabilizasyon
