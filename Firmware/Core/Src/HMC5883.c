#include "HMC5883.h"
//
const float QMC_SCALE_8G = 1.0f / 3750.0f;
float declination_offset_radians;
//
//
//// Magnetic Declination is the correction applied according to your present location
//// in order to get True North from Magnetic North, it varies from place to place.
////
//// The declination for your area can be obtained from http://www.magnetic-declination.com/
//// Take the "Magnetic Declination" line that it gives you in the information,
////
//// Examples:
////   Christchurch, 23° 35' EAST
////   Wellington  , 22° 14' EAST
////   Dunedin     , 25° 8'  EAST
////   Auckland    , 19° 30' EAS
////   SANFINA     , 4°  33' WEST
//
//
//
void HMC5883_SetDeclination( int declination_degs , int declination_mins, char declination_dir )
{
	// Convert declination to decimal degrees
  switch (declination_dir)
  {
    // North and East are positive
    case 'E':
      declination_offset_radians = 0 - ( declination_degs + (1 / 60 * declination_mins)) * (M_PI / 180);
      break;

    // South and West are negative
    case 'W':
      declination_offset_radians =  (( declination_degs + (1 / 60 * declination_mins) ) * (M_PI / 180));
      break;
  }
}
//
//
//
//void HMC5883_SetSamplingMode(I2C_HandleTypeDef* hi2c, uint16_t measure1, uint16_t measure2 , uint16_t rate, uint16_t mode)
//{
//  uint8_t data = (measure1 | measure2 | rate | mode);
//  HAL_I2C_Mem_Write(hi2c, HMC5883L_ADDRESS, CONTROL_REGISTER1 , 1, &data, 1, 10);
//}
//
//
//void HMC5883_SetScaleMode(I2C_HandleTypeDef* hi2c, uint8_t ScaleMode)
//{
//  switch (ScaleMode){
//    case COMPASS_SCALE_30:
//      scale = 0.73;
//      break;
//    case COMPASS_SCALE_12:
//      scale = 0.92;
//      break;
//    case COMPASS_SCALE_08:
//      scale = 1.22;
//      break;
//    case COMPASS_SCALE_02:
//      scale = 1.52;
//      break;
//    default:
//      scale = 0.92;
//      ScaleMode = COMPASS_SCALE_08;
//  }
//
//  uint8_t data = (0 | ScaleMode);
//  HAL_I2C_Mem_Write(hi2c, HMC5883L_ADDRESS, CONTROL_REGISTER2, 1, &ScaleMode, 1, 10);
//}
//
//
//
//uint16_t HMC5883_CompasReadAxis(I2C_HandleTypeDef* hi2c, uint16_t reg)
//{
//  HAL_StatusTypeDef status;
//  uint8_t buffer[2];
//  status = HAL_I2C_Mem_Read(hi2c, HMC5883L_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, buffer, 2, 10);
//  int16_t value = buffer[1] << 8 | buffer[0];
//  return value;
//}
//
//float HMC5883_GetMeasurement(I2C_HandleTypeDef* hi2c){
//
//	float x = (float)HMC5883_CompasReadAxis(hi2c, Data_Output_X_LSB) * scale;
//	float y = (float)HMC5883_CompasReadAxis(hi2c, Data_Output_Y_LSB) * scale;
//	float z = (float)HMC5883_CompasReadAxis(hi2c, Data_Output_Z_LSB) * scale;
//
//	test[0] = x;
//	test[1] = y;
//	test[2] = z;
//
//	float heading = atan2(x, y);
//	heading += declination_offset_radians;
//
//	// Correct for when signs are reversed.
//	if (heading < 0)
//		heading += 2 * M_PI;
//
//	// Check for wrap due to addition of declination.
//	if (heading > 2 * M_PI)
//		heading -= 2 * M_PI;
//
//	// Convert radians to degrees for readability.
//	return heading * 180 / M_PI;
//}
//
////float HMC5883_CompasRead6Axis(I2C_HandleTypeDef* hi2c)
////{
////  uint8_t buffer[6];
////  HAL_I2C_Mem_Read(hi2c, HMC5883L_ADDRESS, COMPASS_DATA_REGISTER, I2C_MEMADD_SIZE_8BIT, (uint8_t *)&buffer, 6, HAL_MAX_DELAY);
////  int16_t x = ((buffer[0] << 8) | buffer[1]) * scale;
////  int16_t y = ((buffer[2] << 8) | buffer[3]) * scale;
////  int16_t z = ((buffer[4] << 8) | buffer[5]) * scale;
////
////  float heading = atan2(x, y);
////  heading += declination_offset_radians;
////
////  // Correct for when signs are reversed.
////  if (heading < 0)
////    heading += 2 * M_PI;
////
////  // Check for wrap due to addition of declination.
////  if (heading > 2 * M_PI)
////    heading -= 2 * M_PI;
////
////  // Convert radians to degrees for readability.
////  return heading * 180 / M_PI;
////}
//
////float degrees = CompasRead6Axis();
//
//
//// To compensate a compass for Tilt sensor and Compass
//float HMC5883_Compensate(float compass_X, float compass_Y, float compass_Z, float pitch, float roll) {
//
//  float IMU_roll = pitch * (M_PI / 180);
//  float IMU_pitch = roll * (M_PI / 180);
//
//  float XH = compass_X * cos(IMU_pitch) + compass_Y * sin(IMU_roll) * sin(IMU_pitch) - compass_Z * cos(IMU_roll) * sin(IMU_pitch);
//  float YH = compass_Y * cos(IMU_roll) + compass_Z * sin(IMU_roll);
//       // Azimuth = atan2(YH / XH)
//  float Azimuth = atan2(YH, XH) * 180 / M_PI;
//  Azimuth += declination_offset_radians; // see https://www.magnetic-declination.com/
//
//  if (Azimuth < 0) {
//    Azimuth += 360;
//  }
//  else if (Azimuth >= 360) {
//    Azimuth -= 360;
//  }
//
//  return Azimuth;
//}
//
//void HMC5883_Init(I2C_HandleTypeDef* hi2c){
//	HMC5883_SetDeclination(0, 47, 'E');
//	HMC5883_SetSamplingMode(hi2c, 0x00, COMPASS_SAMPLE8, COMPASS_DATA_RATE200, COMPASS_CONTINUOUS);
//	HMC5883_SetScaleMode(hi2c, COMPASS_SCALE_08);
//}
//



HAL_StatusTypeDef QMC5883P_Init(I2C_HandleTypeDef *hi2c) {
    HAL_StatusTypeDef status;
    uint8_t config_data;

    // 1. Set Mode Kontinu & ODR 200Hz (0xCF)
    config_data = 0xCF;
    status = HAL_I2C_Mem_Write(hi2c, QMC5883P_I2C_ADDR, QMC_REG_MODE, I2C_MEMADD_SIZE_8BIT, &config_data, 1, HAL_MAX_DELAY);
    if (status != HAL_OK) return status;

    // 2. Set Mode Set/Reset Aktif & Skala ±8G (0x08)
    config_data = 0x08;
    status = HAL_I2C_Mem_Write(hi2c, QMC5883P_I2C_ADDR, QMC_REG_CONFIG, I2C_MEMADD_SIZE_8BIT, &config_data, 1, HAL_MAX_DELAY);

    return status;
}

/**
 * @brief  Membaca data mentah X, Y, Z dari QMC5883P (Teknik Burst Read)
 * @param  hi2c: pointer ke handle I2C STM32
 * @param  data: pointer ke struct hasil pembacaan
 * @retval HAL Status
 */
float QMC5883P_ReadHeading(I2C_HandleTypeDef *hi2c, QMC5883P_Data_t *data) {
    uint8_t raw_buffer[6];
    HAL_StatusTypeDef status;

    // 1. Baca 6 byte sekaligus dari sensor via I2C
    status = HAL_I2C_Mem_Read(hi2c, QMC5883P_I2C_ADDR, QMC_REG_DATA_X_LSB, I2C_MEMADD_SIZE_8BIT, raw_buffer, 6, 100);

    // Proteksi: Jika I2C error/kabel lepas, langsung keluar dan return -1.0f
    if (status != HAL_OK) {
        return -1.0f;
    }

    // 2. Gabungkan byte mentah (Little Endian) ke struct
    data->x = (int16_t)((raw_buffer[1] << 8) | raw_buffer[0]);
    data->y = (int16_t)((raw_buffer[3] << 8) | raw_buffer[2]);
    data->z = (int16_t)((raw_buffer[5] << 8) | raw_buffer[4]);

    // 3. Konversi data mentah ke satuan Gauss fisik menggunakan scale
    float x_gauss = (float)data->x * QMC_SCALE_8G;
    float y_gauss = (float)data->y * QMC_SCALE_8G;

    // 4. Hitung sudut dengan rumus standar navigasi yang benar: atan2f(y, x)
    float heading = atan2f(y_gauss, x_gauss);

    // 5. Tambahkan offset deklinasi wilayah magnetik bumi
    heading += declination_offset_radians;

    // 6. Koreksi batas lingkaran radian (0 hingga 2*PI)
    if (heading < 0.0f)        heading += 2.0f * M_PI;
    if (heading > 2.0f * M_PI) heading -= 2.0f * M_PI;

    // 7. Selesai! Kembalikan hasil dalam bentuk derajat (0 - 360)
    return heading * (180.0f / M_PI);
}
