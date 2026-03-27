//
// Created by BZMDQZ on 2026/2/16.
//

#include "pid.h"
#include "../../Hardware/sensor.h"
#include <tgmath.h>
#include "../Control/element.h"

float roll,pitch,yaw; //横滚（立面滚动） 俯仰（上下） 偏航（平面左右）
short gyrox,gyroy,gyroz;     //陀螺仪
short	aacx,aacy,aacz;      //加速度

#ifdef version2
uint8_t Place_Enable,PWM_Enable=1;
uint8_t Angle_Enable=0;
int Speed_Out_L,Speed_Out_R,Place_Out,Angle_out=0;
float sensor_err=0;
float final_err=0;

int Basic_Speed=0;
#define Max_PWM 6800
#define INTEGRAL_MAX  1000
int Left_Speed,Right_Speed=0;
int Speed_PID[3] = {200,0,100};
float Place_PD[4] = {4.5,0.15,4.5,0.11};
float Angle_PD[4] = {4,0,2,0};

float Place_Control(float NowPoint, float SetPoint, float *TURN_PID);
void Different_Speed();
int PID_Control(int NowPoint, int SetPoint, int *TURN_PID);
void Control()
{
			// update_yaw();

			sensor_err = error_calcaulate();

			final_err = mpuerror_calcaulate(sensor_err,gyroz);

			if(Place_Enable)
			{
				Place_Out=(int)Place_Control(final_err,0,Place_PD);
			}

			if(Angle_Enable)
			{
				Angle_out=(int)Place_Control(yaw,0,Angle_PD);
				Angle_out=MINMAX(Angle_out ,-50, 50);
			}

			Element_Process();

			encode_cal();

			Different_Speed();

			Speed_Out_L=PID_Control(encode_l,Left_Speed,Speed_PID);
			Speed_Out_R=PID_Control(encode_r,Right_Speed,Speed_PID);



			Speed_Out_L=MINMAX( Speed_Out_L ,-Max_PWM, Max_PWM );
			Speed_Out_R=MINMAX( Speed_Out_R ,-Max_PWM, Max_PWM );

			if(PWM_Enable)
			{
				motor_left_set(Speed_Out_L);
				motor_right_set(Speed_Out_R);
//				Motor_SetPWM_L(7200);
//				Motor_SetPWM_R(7200);
			}

}

float Place_Control(float NowPoint, float SetPoint, float *TURN_PID)
{
	static float LastError = 0;
	float KP,KPP,KD,KDD;
	float NowError, Out;
	NowError = SetPoint - NowPoint;
	KP = *TURN_PID;
	KPP= *(TURN_PID+1);
	KD = *(TURN_PID+2);
	KDD= *(TURN_PID+3);
	Out = KP * NowError+(KPP*(NowError*fabs(NowError)))+ KD *(NowError-LastError)+KDD*(gyroz);
	if(fabs(Out)<=5)Out=0;
	LastError = NowError;
	return Out;
}


int PID_Control(int NowPoint, int SetPoint, int *TURN_PID)
{
	static int Integral,LastError = 0;
	int KP,KI,KD,Out,NowError;
	KP = *TURN_PID;
	KI = *(TURN_PID+1);
	KD = *(TURN_PID+2);

	NowError = SetPoint - NowPoint;

	Integral += NowError;
	Integral = MINMAX(Integral, -INTEGRAL_MAX, INTEGRAL_MAX);

	Out = KP * NowError + KI * Integral+KD *(NowError-LastError);
	LastError=NowError;

	return Out;
}

void Different_Speed()
{
 float k;
 float Turn_factor=0.5;

 if(Place_Out >= 0)
	 {
		k = Place_Out * 0.01+Angle_out* 0.01;
		 Left_Speed = Basic_Speed * (1 - k);
		 Right_Speed = Basic_Speed * (1 + k*Turn_factor);
	 }
	 else
	{
		k = -(Place_Out * 0.01+Angle_out* 0.01);
		Left_Speed = Basic_Speed * (1 + k*Turn_factor);
		Right_Speed = Basic_Speed * (1 - k);
  }
}



#endif



#ifdef version1

int left_speed,right_speed;
#define PWM_MAX 7000

float place_pd[4] = {4.5f,0.15f,4.5f,0.11f};    //4.5 0.15 4.5 0.11
float angle_pd[4] = {4.0f,0,2.0f,0};

static int speed_pd(int target, int now);
static float place_pid(float taget, float now,float *PD);
static void Different_Speed();

//中间变量
float sensor_error = 0;
float final_error = 0;
uint8_t place_flag = 1,angle_flag = 0;
int place_out,angle_out = 0;
int left_out,right_out;

int times = 0;
uint8_t Control_flag = 0; // 0: idle (powered on, no mode selected), BIHUAN/KAIHUAN set by buttons

//差速/速度控制基准，全局可调
int Basic_Speed = 50; //加速控制，menu/buttons change between 20..130

void Control() {
    sensor_error = error_calcaulate();
    final_error = mpuerror_calcaulate(sensor_error,gyroz);

    place_out = (int)place_pid(0,final_error,place_pd);

    // angle_out = (int)place_pid(0,yaw,angle_pd);
    // angle_out =  angle_out< -50 ? -50 : (angle_out > 50 ? 50 : angle_out);

    while (left_sanjiao == 1) {
        // times = 5;
        if (sensor_error != 0){return;}
        else if (L1 == 1 || M == 1) {
            left_sanjiao = 0;
            break;
        }
        else {
            motor_left_set(-3000);
            motor_right_set(7000);
            return;
        }

    }
    while (right_sanjiao == 1) {
        // times = 5;
        if (sensor_error != 0){return;}
        else if (R1 == 1 || M == 1) {
            right_sanjiao = 0;
            break;
        }
        else {
            motor_left_set(7000);
            motor_right_set(-3000);
            return;
        }

    }

    encode_cal();
    Different_Speed();

    left_out = speed_pd(left_speed,encode_l);
    right_out = speed_pd(right_speed,encode_r);

    left_out = MINMAX(left_out,-PWM_MAX,PWM_MAX);
    right_out = MINMAX(right_out,-PWM_MAX,PWM_MAX);

    motor_left_set(left_out);
    motor_right_set(right_out);

}

//位置环pi控制器
#define LOC_INTEGRAL_START_ERR 200
#define LOC_INTEGRAL_MAX_VAL 200
// float place_kp=5.3f*0.8f,place_ki,place_kd=4.3f*0.8f;
float place_integral = 0;
//pi
static float place_pid(float taget, float now,float *PD) {
    //version2.0
    static float pre_error = 0;
    float error = taget - now;
    float out = *PD * error + *(PD+2) * (error - pre_error);
    pre_error = error;
    return out;

    // // version1.0
    //  static float pre_error = 0;
    //  float error = taget - now;
    //
    //  // if (error > -LOC_INTEGRAL_START_ERR && error < LOC_INTEGRAL_START_ERR ) {
    //      place_integral += error;
    //      /*积分范围限定，防止积分饱和*/
    //      // if(place_integral > LOC_INTEGRAL_MAX_VAL)
    //      // {
    //      //     place_integral = LOC_INTEGRAL_MAX_VAL;
    //      // }
    //      // else if(place_integral < -LOC_INTEGRAL_MAX_VAL)
    //      // {
    //      //     place_integral = -LOC_INTEGRAL_MAX_VAL;
    //      // }
    //  // }
    //  // float out = *(PD) * error + *(PD+1) * place_integral + *(PD+2) * (error - pre_error);
    //  float out = *(PD) * error + *(PD+1) * (error*fabs(error)) + *(PD+2) * (error - pre_error) + *(PD+3) * gyroz;
    //  if (fabs(out) <= 5)out = 0;
    //  pre_error = error;
    //  return out;
}


//速度环pd控制器
#define SPE_INTEGRAL_START_ERR 200
#define SPE_INTEGRAL_MAX_VAL 1000
float speed_kp= 250,speed_ki = 0,speed_kd = 30; //250 30
float speed_integral = 0;
//pd
static int speed_pd(int target, int now) {
    static float pre_error = 0;
    float error = target - now;

        speed_integral += error;
        /*积分范围限定，防止积分饱和*/
        if(speed_integral > SPE_INTEGRAL_MAX_VAL)
        {
            speed_integral = SPE_INTEGRAL_MAX_VAL;
        }
        else if(speed_integral < -SPE_INTEGRAL_MAX_VAL)
        {
            speed_integral = -SPE_INTEGRAL_MAX_VAL;
        }

    int out = speed_kp * error + speed_ki * speed_integral + speed_kd * (error - pre_error);
    pre_error = error;
    return out;
}

//差速计算，控制转向
// int Basic_Speed = 50;//加速控制 // moved to global above
static void Different_Speed() {
    float k;
    float Turn_factor=0.5f;

    if(place_out >= 0)
    {
        k = place_out * 0.01f;
        // k = place_out * 0.01f + angle_out* 0.01f;
        left_speed = Basic_Speed * (1 - k);
        right_speed = Basic_Speed * (1 + k*Turn_factor);
    }
    else
    {
        k = -place_out * 0.01f;
        // k = -(place_out * 0.01 + angle_out* 0.01);
        left_speed = Basic_Speed * (1 + k*Turn_factor);
        right_speed = Basic_Speed * (1 - k);
    }
}
#endif