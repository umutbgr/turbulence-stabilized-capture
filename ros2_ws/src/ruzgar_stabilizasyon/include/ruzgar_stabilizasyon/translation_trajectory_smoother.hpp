#pragma once

#include <opencv2/core.hpp>

namespace ruzgar_stabilizasyon
{

/// Kare-kare oteleme olcumlerinin kumulatif toplamini (kameranin gercek
/// yoru/trajectory) dusuk gecirgen filtre ile yumusatip, gercek konumu bu
/// yumusak yoruna geri cekecek duzeltmeyi uretir. Klasik dijital goruntu
/// stabilizasyonu yaklasimi (OpenCV videostab, Gyroflow vb. ile ayni
/// prensip): titresim = gercek yorunun yumusatilmis yorudan sapmasidir.
class TranslationTrajectorySmoother
{
public:
  /// smoothing_alpha: 0-1 arasi, dusuk deger = daha agresif yumusatma
  /// (daha fazla titresim bastirir, ama gercek kamera hareketini de
  /// geciktirir).
  explicit TranslationTrajectorySmoother(double smoothing_alpha = 0.15);

  /// raw_translation_px: bu kare ile onceki kare arasindaki olculen
  /// oteleme. Donus degeri: bu kareye uygulanmasi gereken duzeltme
  /// (gercek kumulatif konum - yumusatilmis kumulatif konum).
  cv::Point2d update(const cv::Point2d & raw_translation_px);

  void reset();

private:
  double alpha_;
  cv::Point2d cumulative_px_;
  cv::Point2d smoothed_cumulative_px_;
  bool initialized_;
};

}  // namespace ruzgar_stabilizasyon
