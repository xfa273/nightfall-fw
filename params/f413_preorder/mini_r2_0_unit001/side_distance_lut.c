#include "sensor_distance.h"

/* Legacy r2.0 side reference. Keep independent of shared F405 defaults. */
void sensor_distance_load_profile_luts(void)
{
  static const uint16_t s_mm_fine[] = {
    0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
   10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
   20, 30, 40, 50, 60, 70, 80, 90
  };
  static const uint16_t s_l_side_fine[] = {
    1979, 1856, 1732, 1599, 1495, 1381, 1273, 1199, 1116, 1024,
     948,  894,  843,  794,  746,  706,  660,  634,  592,  562,
     532,  336,  225,  159,  118,   89,   68,   53
  };
  static const uint16_t s_r_side_fine[] = {
    2230, 2074, 1939, 1778, 1649, 1565, 1418, 1302, 1216, 1131,
    1075,  993,  915,  890,  807,  776,  745,  691,  651,  619,
     576,  378,  233,  157,  105,   79,   62,   45
  };
  const size_t n = sizeof(s_mm_fine) / sizeof(s_mm_fine[0]);
  (void)sensor_distance_set_lut_l(s_mm_fine, s_l_side_fine, n);
  (void)sensor_distance_set_lut_r(s_mm_fine, s_r_side_fine, n);
}
