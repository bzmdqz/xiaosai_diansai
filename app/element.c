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
/*
 * 全局状态说明：
 * Element_Flag: 当前是否处于某个元素控制流程（0=默认巡线）
 * *_Flag: 各元素的子状态机阶段号
 * Turnback_time: 掉头流程中的软计时计数（按控制周期累加）
 * Speed_Choice: 统一速度档位表，元素流程按阶段切换
 */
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
int Speed_Choice[5]={65,0,105,80,40};
int Ring_Turn=0;
int Ten_Temp=0;



void Element_Process()
{
		/*
		 * 元素总调度入口：
		 * 默认先执行 Normal 保底恢复。
		 * 比赛时按需打开对应元素处理函数，避免多元素同时抢控制权。
		 */
		Element_Normal();
	 //    Element_Turnback();
		// Element_MoreRing();
		// Element_Ring();
		// Element_Noline();
		// Element_Stop();
		// Element_Ten();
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
	/* 第 0 阶段：第一次全亮触发十字流程，置位元素状态并清里程 */
	if ((Ten_Flag==0)&&(L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1))
	{
		Clear_Location();
		Element_Flag=1;
		Ten_Flag=1;  	
	}	
	/* 第 1/2 阶段：按里程切换速度档位，提升通过稳定性 */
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

	/* 第 2 阶段：再次全亮后进入关键转向，关闭位置环并给固定偏置 */
	if ((Ten_Flag==2)&&(L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1))
	{
		Clear_Location();
		Ten_Flag=3;  
		Place_Enable=0;
		Place_Out=80;
	}	
	/* 第 3 阶段：检测到中路恢复后重新启用位置环 */
	if(Ten_Flag==3&&Location>10&& M == 1)
	{
	 Place_Enable=1;
	 Ten_Flag=4;			
	}	
	/* 第 4 阶段：按里程分段调速，兼顾稳定与通过速度 */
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
		/* 再次全亮：准备进入下一段转向动作，先归零 yaw 与里程 */
		yaw = 0.0f;
		Basic_Speed=40;
		Ten_Flag=5;
		Clear_Location();
		Place_Enable=0;
		Place_Out=-75;
	}	
	/* 第 5 阶段：达到姿态条件后结束该段固定转向 */
	if(Ten_Flag==5&&(Location>10&&fabs(yaw)>20))
	{
		Basic_Speed=45;
		Place_Out=0;
		Ten_Flag=6;
		Clear_Location();
	}	
	if(Ten_Flag==6&&(Location>10&&M == 1))
	{
		/* 回到线中后恢复位置环 */
		Place_Enable=1;
		Ten_Flag=7;
	}	
	/* 第 7 阶段：边缘组合触发下一次固定转向 */
	if(Ten_Flag==7&&((L2 == 1&& R2 == 1)))//(L2 == 1&& R2 == 0)||
	{
		Ten_Flag=8;
		Clear_Location(); 
		Place_Enable=0;
		Place_Out=-60;
	}
	if(Ten_Flag==8&&(Location>5&&M == 1))
	{
		/* 中路恢复后重新接管 */
		Place_Enable=1;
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
		/* 高置信全亮 + 足够里程：进入下一固定转向段 */
	 yaw = 0.0f;
	 Clear_Location();
	 Place_Enable=0;
	 Ten_Flag=10;	
	 Place_Enable=0;
	 Place_Out=-90;
	}	
	if(Ten_Flag==10&&Location>10&&M == 1 )
	{
	 /* 回中后恢复 */
	 Place_Enable=1;
	 Ten_Flag=11;
	}
	
	if(Ten_Flag==11 &&(L2 == 0&& R2 == 1)&&yaw>60)
	{
	 /* 姿态达到阈值后执行最后一段固定转向 */
	 Clear_Location();
	 Place_Enable=0;
	 Ten_Flag=12;	
	 Place_Enable=0;
	 Place_Out=-90;
	}	
	if(Ten_Flag==12&&Location>8&&M == 1 )
	{
	 /* 十字流程尾声：恢复位置环并给目标巡线速度 */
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
	/* 允许条件：只在特定流程窗口内检测圆环，减少互相误触发 */
	if(Element_Flag==0&&Ring_Flag==0&&Noline_Flag==4&&Ten_Flag==1)
	{
			/* 一次触发：疑似入环特征 */
			if(R2==1&&M==1&&(L1==0||R1==0)&&L2==0)
		{		
				Ring_Flag=1;	
				Clear_Location();			
		}
	}
	/* 二次确认：走一小段里程后再次识别，降低偶发抖动误判 */
	if(Ring_Flag==1&&Location>=10.5)
	{		
		if((L1==0&&M==1&&R1==0)||((L1==1||R1==1)&&M==1))
		{
			Ring_Flag=2;	
			Clear_Location();	
			Element_Flag=1;	
			Place_Enable=0;
			Place_Out=-15;
		}
		else{Ring_Flag=0;}
	}
	/* 正式入环后恢复巡线并提高速度 */
	if(Ring_Flag==2&&Location>30)
	{
		Place_Enable=1;
		Ring_Flag=3;
		Basic_Speed=Speed_Choice[2];
		
	}
	/* 出环切线阶段：再次短时固定偏置 */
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
	/* 圆环流程收尾，回到默认状态 */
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
		/* 一次触发：5 路全灭，进入断线候选态并开始计程 */
		if (Element_Flag == 0 &&Noline_Flag==0)
		{
			if (L2 == 0 && L1 == 0 && M == 0 && R1 == 0 && R2 == 0)
	      { 	  
					Noline_Flag = 1;
					Clear_Location();
	      }  								
    }
	/* 二次确认：里程阈值后仍全灭才判定为真实断线 */
	if(Noline_Flag==1)	
	{
			if(L2==0&&L1==0&&M==0&&R1==0&&R2==0)
			{
				if(Location>19)
				{
				Element_Flag=2;
				Place_Enable=0;							
				Place_Out= -100;
				Noline_Flag=2;	
				Clear_Location();
				}		
			}
			else
				{
					Clear_Location();	
					Noline_Flag=0;
				}	
	}
	/* 固定偏置转向完成后，进入固定 PWM 直行穿越阶段 */
	if(Noline_Flag==2&&Location>25)
	{
		Noline_Flag=3;
		PWM_Enable=0;
		motor_left_set(6000);
		motor_right_set(6000);
	}	
	/* 重新见线后，退出断线流程并恢复默认巡线 */
	if(Noline_Flag==3&&Location>=50&&(L2==1||L1==1||M==1||R1==1||R2==1))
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
		/* 在既定阶段窗口内检测停车区，避免提前停车 */
		if (Ten_Flag==13&&Stop_Flag ==0)
		{
			/* 全亮触发停车流程 */
			if (L2 == 1 && L1 == 1 && M == 1 && R1 == 1 && R2 == 1)
			{   
			    Element_Flag=3;
				Stop_Flag = 1;  
			  	Clear_Location();						
			}
		}
		if (Stop_Flag == 1&&Location>30) 
		{
			/* 进入停车段：关闭位置环并切到最低速 */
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
 /* 多圆环：通过连续子状态机交替“固定偏置转向”与“恢复巡线” */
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
	/* 第一阶段：依次经过多个十字触发点，建立掉头流程上下文 */
	if (Turnback_Flag==0&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{
		Element_Flag=1;
		Turnback_Flag=1;
		Clear_Location();			
	}
	if(Turnback_Flag==1&&Location>=50)
	{Turnback_Flag=2;}
	
	
	
	if (Turnback_Flag==2&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{
		Clear_Location();	
		Turnback_Flag=3;
	}
	if(Turnback_Flag==3&&Location>=50)
	{Turnback_Flag=4;}	
	
	
if (Turnback_Flag==4&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{
		Clear_Location();	
		Turnback_Flag=5;
	}
	if(Turnback_Flag==5&&Location>=50)
	{Turnback_Flag=6;}		
	
	/* 第二阶段：停车等待与掉头动作 */
	if (Turnback_Flag==6&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{		
		Place_Enable=0;
		Basic_Speed=Speed_Choice[1];
		Turnback_Flag=7;
	}
	if(Turnback_Flag==7)
	{
		Turnback_time++;
		Clear_Location();
	}
	if (Turnback_Flag==7&&Turnback_time>=200)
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
	if (Turnback_Flag==9)
	{
		Place_Enable=0;	
		motor_left_set(2000);
		motor_right_set(-2000);
		Turnback_time++;
	}
	/* 回到中路且计时满足后，恢复巡线控制 */
	if (Turnback_Flag==9&& M == 1&&Turnback_time>50)
	{
		Turnback_time=0;
		Place_Enable=1;
		PWM_Enable=1;	
		Turnback_Flag=10;
		Basic_Speed=Speed_Choice[0];
	}	
	
	/* 第三阶段：掉头后前进，按识别点与里程推进至最终停车 */
	if (Turnback_Flag==10&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{
		Turnback_Flag=11;
		Clear_Location();			
	}
	if(Turnback_Flag==11&&Location>=150)
	{
		Basic_Speed=Speed_Choice[1];			
		Turnback_time++;	
	}

	if(Turnback_Flag==11&&Turnback_time>=500)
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
	
	
	if (Turnback_Flag==14&&(L2 == 1&& L1 == 1&& M == 1&& R1 == 1))
	{
		Turnback_Flag=15;
		Clear_Location();			
	}
	if(Turnback_Flag==15&&Location>=10)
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







