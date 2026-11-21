/* 깨뜨리는 시험 자료: 옛 이름 P_IMU_FS_GYRO를 #if로 부른다(조용히 0이 됨) */
#if P_IMU_FS_GYRO == 2000
#endif
/* 위반이 아님: 값이 null인 키는 _MISSING 표시가 있으면 바탕 이름을 #else 쪽에서 불러도 된다 */
#ifdef P_NULL_KEY_MISSING
#else
static const float th = P_NULL_KEY;
#endif
