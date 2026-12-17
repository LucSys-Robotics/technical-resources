#include "filter.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
float K1 =0.02; 
float angle, angle_dot; 	
float Q_angle=0.001;// Process-noise covariance
float Q_gyro=0.003;//0.003: process-noise covariance; represented as a one-row, two-column matrix
float R_angle=0.5;// Measurement-noise covariance (measurement error)
float dt=0.005;//                 
char  C_0 = 1;
float Q_bias, Angle_err;
float PCt_0, PCt_1, E;
float K_0, K_1, t_0, t_1;
float Pdot[4] ={0,0,0,0};
float PP[2][2] = { { 1, 0 },{ 0, 1 } };

/**************************************************************************
Function: simple Kalman filter
Parameters: acceleration and angular velocity
Returns: none
**************************************************************************/
void Kalman_Filter(float Accel,float Gyro)		
{
	angle+=(Gyro - Q_bias) * dt; //Prior estimate
	Pdot[0]=Q_angle - PP[0][1] - PP[1][0]; // Derivative of the prior estimation-error covariance Pk

	Pdot[1]=-PP[1][1];
	Pdot[2]=-PP[1][1];
	Pdot[3]=Q_gyro;
	PP[0][0] += Pdot[0] * dt;   // Integrate the derivative of the prior estimation-error covariance Pk
	PP[0][1] += Pdot[1] * dt;   // Prior estimation-error covariance
	PP[1][0] += Pdot[2] * dt;
	PP[1][1] += Pdot[3] * dt;
		
	Angle_err = Accel - angle;	//zk minus the prior estimate
	
	PCt_0 = C_0 * PP[0][0];
	PCt_1 = C_0 * PP[1][0];
	
	E = R_angle + C_0 * PCt_0;
	
	K_0 = PCt_0 / E;
	K_1 = PCt_1 / E;
	
	t_0 = PCt_0;
	t_1 = C_0 * PP[0][1];

	PP[0][0] -= K_0 * t_0;		 //Posterior estimation-error covariance
	PP[0][1] -= K_0 * t_1;
	PP[1][0] -= K_1 * t_0;
	PP[1][1] -= K_1 * t_1;
		
	angle	+= K_0 * Angle_err;	 //Posterior estimate
	Q_bias	+= K_1 * Angle_err;	 //Posterior estimate
	angle_dot   = Gyro - Q_bias;	 //Derivative of the posterior estimate: angular velocity
}

/**************************************************************************
Function: first-order complementary filter
Parameters: acceleration and angular velocity
Returns: none
**************************************************************************/
void Yijielvbo(float angle_m, float gyro_m)
{
   angle = K1 * angle_m+ (1-K1) * (angle + gyro_m * 0.005);
}
