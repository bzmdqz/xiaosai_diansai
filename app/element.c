#include <stdint.h>

#include "element.h"
#include "control.h"
#include "encode/encode.h"
#include "mpu6050/mpu6050.h"
#include "motor/motor.h"
#include "sensor/sensor.h"
#include <math.h>

/*
 * 元素处理总原则（参考 PDF 巡线思路）
 * - 元素识别采用状态机，不用单次触发直接动作。
 * - 每个元素基本流程：触发 -> 二次确认 -> 执行动作 -> 恢复巡线。
 * - 动作推进以编码器里程 Location 为主，辅以传感器组合和姿态角。
 * - 关键转向阶段可临时关闭位置环（Place_Enable=0）并注入固定 Place_Out。
 * - 丢线穿越阶段可临时关闭 PWM 环（PWM_Enable=0）并给固定 PWM。
 */

/************************???***************************/

//????????

uint8_t Element_Flag=0;
uint8_t Ten_Flag=0;
uint8_t Ring_Flag=0;
uint8_t Noline_Flag=0;
uint8_t Stop_Flag = 0;
uint8_t MoreRing_Flag=0;
uint8_t Right_Flag=0;
uint8_t Turnback_Flag=0;
int Turnback_time=0;
uint8_t K=0;
int Speed_Choice[5]={65,0,105,80,40};    //??????
int Ring_Turn=0;
int Ten_Temp=0;
/************************???????***************************/
//??????????????????????

void Element_Process()
{
		Element_Normal();		//?????????????????????
	 //    Element_Turnback();
		// Element_MoreRing();		//??????
		// Element_Ring();			//???
		// Element_Noline();		//???????
		// Element_Stop();			//???
		// Element_Ten();			//???????δ??????
		// Element_Right();
}

/*
 * 默认巡线态：
 * 当不处于任何元素动作中（Element_Flag==0），恢复常规控制开关。
 */
void Element_Normal()
{
 if(Element_Flag==0)
 {
	 Place_Enable=1;
	 PWM_Enable=1;
	 Stop_Flag = 0;
//	 Basic_Speed=Speed_Choice[4];   //??????????????????????????????
 }
}

/*
 * 十字元素处理：
 * - 多次“全亮”作为阶段触发点；
 * - 阶段间用里程和 yaw 条件推进；
 * - 在关键转向段关闭位置环并给固定 Place_Out，过段后恢复。
 */
void Element_Ten()
{
	if ((Ten_Flag==0)&&(L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1))
	{
		Clear_Location();
		Element_Flag=1;
		Ten_Flag=1;  	
	}	
	if(Ten_Flag==1||Ten_Flag==2)
	{		
		if(Location<100)Basic_Speed=100;	
		else if(Location>150&&Location<650){Basic_Speed=Speed_Choice[0]+5;}
		else if(Location>700&&Location<800){Basic_Speed=Speed_Choice[3];}
		else{Basic_Speed=Speed_Choice[0];}
	}		
	if(Ten_Flag==1&&Location>30)
	{
		Ten_Flag=2;	
	}

	if ((Ten_Flag==2)&&(L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1))
	{
		Clear_Location();
		Ten_Flag=3;  
		Place_Enable=0;//??????  
		Place_Out=80; //?????????????
	}	
	if(Ten_Flag==3&&Location>10&& M == 1)
	{
	 Place_Enable=1;
	 Ten_Flag=4;			
	}	
	if(Ten_Flag==4)
	{		
		if(Location<50){Basic_Speed=Speed_Choice[0]-5;}
		else if(Location>100&&Location<150){Basic_Speed=50;}
		else if(Location>150&&Location<200){Basic_Speed=Speed_Choice[2];}
		else if(Location>200&&Location<270){Basic_Speed=Speed_Choice[2]-15;}
		else
		{Basic_Speed=Speed_Choice[0];}
	}	 
	if(Ten_Flag==4&&L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1)
	{
		yaw = 0.0f;
		Basic_Speed=40;
		Ten_Flag=5;
		Clear_Location();
		Place_Enable=0;//??????  
		Place_Out=-75; //?????????????   		
	}	
	if(Ten_Flag==5&&(Location>10&&fabs(yaw)>20))
	{
		Basic_Speed=45;
		Place_Out=0;
		Ten_Flag=6;
		Clear_Location();
	}	
	if(Ten_Flag==6&&(Location>10&&M == 1))
	{
		Place_Enable=1;
		Ten_Flag=7;
	}	
	if(Ten_Flag==7&&((L2 == 1&& R2 == 1)))//(L2 == 1&& R2 == 0)||
	{
		Ten_Flag=8;
		Clear_Location(); 
		Place_Enable=0;//??????  
		Place_Out=-60; //?????????????   
	}
	if(Ten_Flag==8&&(Location>5&&M == 1))
	{
		Place_Enable=1;//??????  	
		Ten_Flag=9;
		Basic_Speed=Speed_Choice[0]-5;
	}		
	if(Ten_Flag==9)
	{
		if(Location>120&&Location<200)
		{Basic_Speed=Speed_Choice[2]+5;}
		else{Basic_Speed=Speed_Choice[0]-5;}
	}
	
	if(Ten_Flag==9 &&(L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1)&&Location>150)
	{
	 yaw = 0.0f;
	 Clear_Location();
	 Place_Enable=0;
	 Ten_Flag=10;	
	 Place_Enable=0;//??????  
	 Place_Out=-90; //?????????????
	}	
	if(Ten_Flag==10&&Location>10&&M == 1 )
	{
	 Place_Enable=1;
	 Ten_Flag=11;
	}
	
	if(Ten_Flag==11 &&(L2 == 0&& R2 == 1)&&yaw>60)
	{
	 Clear_Location();
	 Place_Enable=0;
	 Ten_Flag=12;	
	 Place_Enable=0;//??????  
	 Place_Out=-90; //?????????????
	}	
	if(Ten_Flag==12&&Location>8&&M == 1 )
	{
	 Place_Enable=1;
	 Ten_Flag=13;
	 Basic_Speed=Speed_Choice[2]-10;
	}	
	
}	

/*
 * 圆环元素处理：
 * - 先一次触发，再走固定里程后二次确认，降低误判；
 * - 入环切线阶段给固定转向偏置；
 * - 入环后恢复常规巡线，并在出环阶段重复同样策略。
 */
void Element_Ring()
{
	if(Element_Flag==0&&Ring_Flag==0&&Noline_Flag==4&&Ten_Flag==1)	//????????????&&Noline_Flag==4&&Ten_Flag==1?????????????????????????????????????????
	{
			//????μ????
			if(R2==1&&M==1&&(L1==0||R1==0)&&L2==0)//???μ??
		{		
				Ring_Flag=1;	
				Clear_Location();			
		}
	}
		//????μ?????10cm????м???????
	if(Ring_Flag==1&&Location>=10.5)
	{		
		if((L1==0&&M==1&&R1==0)||((L1==1||R1==1)&&M==1))
		{
			Ring_Flag=2;	
			Clear_Location();	
			Element_Flag=1;	
			Place_Enable=0;//??????
			Place_Out=-15; //?????????????
		}
		else{Ring_Flag=0;}
	}
		//???????????????????
	if(Ring_Flag==2&&Location>30)
	{
		Place_Enable=1;
		Ring_Flag=3;
		Basic_Speed=Speed_Choice[2];
		
	}
	//???????????????
	if(Ring_Flag==3&&Location>380)
	{
		if(L2==1&&M==1&&R2==0)
		{
			Clear_Location();	
			Place_Enable=0;
			Place_Out=-15;	
			Ring_Flag=4;			
		}
	}
	//????????
	if(Ring_Flag==4&&Location>50)
	{
		Element_Flag=0;
		K=1;
		Ring_Flag=5;
		Clear_Location();
		
	}
}


/*
 * 断线/丢线处理：
 * - 全灭先记为候选，不立即动作；
 * - 达到里程阈值后仍全灭才确认断线；
 * - 先固定转向，再固定 PWM 穿越；
 * - 重新见线后恢复默认巡线。
 */
void Element_Noline()
{
		if (Element_Flag == 0 &&Noline_Flag==0)
		{
			if (L2 == 0 && L1 == 0 && M == 0 && R1 == 0 && R2 == 0)  //???????????????е????
	      { 	  
					Noline_Flag = 1;
					Clear_Location();					//???????????????????·??
	      }  								
    }
	if(Noline_Flag==1)	
	{
			if(L2==0&&L1==0&&M==0&&R1==0&&R2==0)
			{
				if(Location>19)							//?????·?????19???????????????????????У?????????
				{
				Element_Flag=2;
				Place_Enable=0;							
				Place_Out= -100;						//?????????????????????
				Noline_Flag=2;	
				Clear_Location();						//?????????????????????ж????????????????????????
				}		
			}
			else
				{
					Clear_Location();	
					Noline_Flag=0;
				}	
	}
	if(Noline_Flag==2&&Location>25)		//???????????????????????
	{
		Noline_Flag=3;
		PWM_Enable=0;
		motor_left_set(6000);						//???ù????????
		motor_right_set(6000);
	}	
	if(Noline_Flag==3&&Location>=50&&(L2==1||L1==1||M==1||R1==1||R2==1))//?????????????????
		{
			
			Noline_Flag=4;
			Element_Flag=0;
			Clear_Location();	
		}
}

/*
 * 停车元素处理：
 * - 在预定阶段识别全亮触发停车；
 * - 达到里程阈值后将基础速度切换到停车档。
 */
void Element_Stop()
{
		if (Ten_Flag==13&&Stop_Flag ==0) 					//??????????????????????????????????·????
		{
			if (L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1)		//?????????????????????????????????λ??????
			{   
			    Element_Flag=3;
				Stop_Flag = 1;  
			  	Clear_Location();						
			}
		}
		if (Stop_Flag == 1&&Location>30) 
		{
			Place_Enable=0;
			Basic_Speed=Speed_Choice[1];
			
		}
		
}


			/*
			 * 多圆环处理：
			 * 与圆环类似，采用分段状态机推进；
			 * 每段在“固定偏置转向”和“恢复巡线”之间切换。
			 */




void Element_MoreRing()
{
 if(Element_Flag==1&&MoreRing_Flag==0&&Ten_Flag==8)
	{ 
		if (L2 == 1&& L1 == 1&& M == 1&& R1 == 1)
		{
			MoreRing_Flag=1;
			Element_Flag=2;
			Place_Enable=0;
			Place_Out=-35;
			Clear_Location();	
		}
	}
 if(MoreRing_Flag==1&&Location>3)
	{
		Place_Enable=1;
		MoreRing_Flag=2;
	}	
 if ( MoreRing_Flag==2 && L1 == 1&& M == 1&& R1 == 1&&R2 == 1 )
		{
			MoreRing_Flag=3;
			Place_Enable=0;
			Place_Out=35;
			Clear_Location();	
		}
	
 if(MoreRing_Flag==3&&Location>3)
	{
		Place_Enable=1;
		MoreRing_Flag=4;
	}	
if ( MoreRing_Flag==4&&L2 == 1&& L1 == 1&& M == 1&& R1 == 1 )
		{
			MoreRing_Flag=5;
			Place_Enable=0;
			Place_Out=-35;
			Clear_Location();	
		}
	
 if(MoreRing_Flag==5&&Location>5)
	{
		Place_Enable=1;
		MoreRing_Flag=6;
	}	
if ( MoreRing_Flag==6&& R1 ==1&& R2 ==1 )
		{
			MoreRing_Flag=7;
			Place_Enable=0;
			Place_Out=-80;
			Clear_Location();	
		}
	
 if(MoreRing_Flag==7&&Location>5&&M == 1)
	{
		Place_Enable=1;
		MoreRing_Flag=8;
	}	
}

/*
 * 掉头流程：
 * - 通过多个十字识别点推进状态；
 * - 中间包含停车计时、反向转动、回正识别；
 * - 最终回到停车/低速状态。
 */
void Element_Turnback()  //???
{
	if (Turnback_Flag==0&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1)) //????????
	{
		Element_Flag=1;
		Turnback_Flag=1;
		Clear_Location();			
	}
	if(Turnback_Flag==1&&Location>=50)	//??????????
	{Turnback_Flag=2;}
	
	
	
	if (Turnback_Flag==2&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1)) //????????
	{
		Clear_Location();	
		Turnback_Flag=3;
	}
	if(Turnback_Flag==3&&Location>=50) //??????????
	{Turnback_Flag=4;}	
	
	
if (Turnback_Flag==4&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1)) //?????????
	{
		Clear_Location();	
		Turnback_Flag=5;
	}
	if(Turnback_Flag==5&&Location>=50) //??????????
	{Turnback_Flag=6;}		
	
	
	if (Turnback_Flag==6&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1)) //????????
	{		
		Place_Enable=0;
		Basic_Speed=Speed_Choice[1];	//???
		Turnback_Flag=7;
	}
	if(Turnback_Flag==7)
	{
		Turnback_time++;      //????????
		Clear_Location();
	}
	if (Turnback_Flag==7&&Turnback_time>=200)  //???2s
	{ 				
		Turnback_Flag=8;
	}
	if (Turnback_Flag==8)
	{			
		Place_Enable=0;	
		PWM_Enable=0;	
		Turnback_time=0;
		Turnback_Flag=9;		
	}
	if (Turnback_Flag==9)    //??????
	{
		Place_Enable=0;	
		motor_left_set(2000);
		motor_right_set(-2000);
		Turnback_time++;
	}
	if (Turnback_Flag==9&& M == 1&&Turnback_time>50)  //??????????????????
	{
		Turnback_time=0;
		Place_Enable=1;
		PWM_Enable=1;	
		Turnback_Flag=10;
		Basic_Speed=Speed_Choice[0];  //??????????
	}	
	
	if (Turnback_Flag==10&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))  //?????????
	{
		Turnback_Flag=11;
		Clear_Location();			
	}
	if(Turnback_Flag==11&&Location>=150)  //????????  ???????location????????
	{
		Basic_Speed=Speed_Choice[1];			
		Turnback_time++;	
	}

	if(Turnback_Flag==11&&Turnback_time>=500)   //???5s
	{
		Turnback_Flag=12;
		Basic_Speed=Speed_Choice[0];	
	}
			
	if (Turnback_Flag==12&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))   
	{
		Turnback_Flag=13;
		Clear_Location();			
	}
	if(Turnback_Flag==13&&Location>=30)
	{Turnback_Flag=14;}	
	
	
	if (Turnback_Flag==14&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))  //????????
	{
		Turnback_Flag=15;
		Clear_Location();			
	}
	if(Turnback_Flag==15&&Location>=10)  //??????????? ???????
	{
		Turnback_Flag=16; 
		Basic_Speed=Speed_Choice[1];	
	}	
		
}

/* 清零里程：用于阶段切换时重新计程 */
void Clear_Location(void)
{
	Location = 0.0f;
}







