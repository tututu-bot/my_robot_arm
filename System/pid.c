#include "pid.h"
#include <math.h>

/**
  * @brief  PID 初始化
  * @param  Kp/Ki/Kd 三个增益
  * @param  OutMax/OutMin 输出限幅
  * @note   积分分离阈值 ErrIntThreshold 默认为 0（不启用），需要时单独赋值
  */
void PID_Init(PID_t *p, float Kp, float Ki, float Kd, float OutMax, float OutMin)
{
	p->Target = 0;
	p->Actual = 0;
	p->Out = 0;

	p->Err0 = 0;
	p->Err1 = 0;
	p->ErrInt = 0;
	p->ErrIntThreshold = 0;

	p->Kp = Kp;
	p->Ki = Ki;
	p->Kd = Kd;

	p->OutMax = OutMax;
	p->OutMin = OutMin;
}

/**
  * @brief  清空历史误差，用于切换目标或重启控制
  */
void PID_Clear(PID_t *p)
{
	p->Err0 = 0;
	p->Err1 = 0;
	p->ErrInt = 0;
}

/**
  * @brief  位置式 PID 计算，每个控制周期调用一次
  * @note   积分项只在误差小于 ErrIntThreshold 时累加（积分分离），
  *         ErrIntThreshold 为 0 表示不启用分离，一直累加
  */
void PID_Update(PID_t *p)
{
	p->Err1 = p->Err0;
	p->Err0 = p->Target - p->Actual;

	if (p->Ki != 0)
	{
		if (p->ErrIntThreshold == 0)
		{
			p->ErrInt += p->Err0;
		}
		else if (fabs(p->Err0) < p->ErrIntThreshold)
		{
			p->ErrInt += p->Err0;
		}
		else
		{
			p->ErrInt = 0;
		}
	}
	else
	{
		p->ErrInt = 0;
	}

	p->Out = p->Kp * p->Err0
		   + p->Ki * p->ErrInt
		   + p->Kd * (p->Err0 - p->Err1);

	if (p->Out > p->OutMax) {p->Out = p->OutMax;}
	if (p->Out < p->OutMin) {p->Out = p->OutMin;}
}
