#include "Controll.h"
extern UART_HandleTypeDef huart6;
extern float pitch_angle;
Pitch_PIDTypeDef Pit;
Yaw_PIDTypeDef Yaw;
Distance_PIDTypeDef Distance;
extern float yaw_Init;
float Pit_PID_Calculate(Pitch_PIDTypeDef *pidTypeDef, float PitchMeasure)
{
    pidTypeDef->PitchMeasure = PitchMeasure;

    pidTypeDef->PitchLastError = pidTypeDef->PitchError;
    pidTypeDef->RPMLastOutput = pidTypeDef->RPMOutput;

    pidTypeDef->PitchError = pidTypeDef->PitchSetting - pidTypeDef->PitchMeasure;

    pidTypeDef->KPOut = pidTypeDef->KP * pidTypeDef->PitchError;
    pidTypeDef->KIOut += pidTypeDef->KI * pidTypeDef->PitchError;
    pidTypeDef->KDOut = pidTypeDef->KD * (pidTypeDef->PitchError - pidTypeDef->PitchLastError);

    if (pidTypeDef->KIOut > pidTypeDef->IntegralLimit)
    {
        pidTypeDef->KIOut = pidTypeDef->IntegralLimit;
    }
    else if (pidTypeDef->KIOut < -pidTypeDef->IntegralLimit)
    {
        pidTypeDef->KIOut = -pidTypeDef->IntegralLimit;
    }

    pidTypeDef->RPMOutput = pidTypeDef->KPOut + pidTypeDef->KDOut + pidTypeDef->KIOut;
    pidTypeDef->RPMOutput = 0.7f * pidTypeDef->RPMOutput + 0.3f * pidTypeDef->RPMLastOutput;
    if (pidTypeDef->RPMOutput > pidTypeDef->MaxRPMOutput)
    {
        pidTypeDef->RPMOutput = pidTypeDef->MaxRPMOutput;
    }
    else if (pidTypeDef->RPMOutput < -pidTypeDef->MaxRPMOutput)
    {
        pidTypeDef->RPMOutput = -pidTypeDef->MaxRPMOutput;
    }

    return pidTypeDef->RPMOutput;
}
void Pitch_PID_Init(void)
{
    Pit.PitchSetting = 0.0f;
    Pit.ControlPeriodSec = 0.01f;
    Pit.KP = 3.0f;
    Pit.KI = 0.0f;
    Pit.KD = 600.0f;

    Pit.IntegralLimit = 50.0f;
    Pit.MaxRPMOutput = 150.0f;
    Pit.PitchMeasure = 0.0f;
    Pit.PitchLastError = 0.0f;
    Pit.RPMLastOutput = 0.0f;
    Pit.PitchError = 0.0f;
    Pit.KPOut = 0.0f;
    Pit.KIOut = 0.0f;
    Pit.KDOut = 0.0f;
    Pit.RPMOutput = 0.0f;
    Pit.FunctionCalPID = Pit_PID_Calculate;
}
void Yaw_PID_Init(void)
{
    Yaw.YawSetting = yaw_Init;
    Yaw.ControlPeriodSec = 0.01f;
    Yaw.KP = 1.2f;
    Yaw.KI = 0.00f;
    Yaw.KD = 1.0f;

    Yaw.IntegralLimit = 50.0f;
    Yaw.MaxYawOutput = 50.0f;
    Yaw.YawMeasure = 0.0f;
    Yaw.YawLastError = 0.0f;
    Yaw.YawLastOutput = 0.0f;
    Yaw.YawError = 0.0f;
    Yaw.KPOut = 0.0f;
    Yaw.KIOut = 0.0f;
    Yaw.KDOut = 0.0f;
    Yaw.YawOutput = 0.0f;
    Yaw.FunctionCalPID = Yaw_PID_Calculate;
}
float Yaw_PID_Calculate(Yaw_PIDTypeDef *YawTypeDef, float YawMeasure)
{
    YawTypeDef->YawMeasure = YawMeasure;

    YawTypeDef->YawLastError = YawTypeDef->YawError;
    YawTypeDef->YawLastOutput = YawTypeDef->YawOutput;

    YawTypeDef->YawError = YawTypeDef->YawSetting - YawTypeDef->YawMeasure;

    YawTypeDef->KPOut = YawTypeDef->KP * YawTypeDef->YawError;
    YawTypeDef->KIOut += YawTypeDef->KI * YawTypeDef->YawError;
    YawTypeDef->KDOut = YawTypeDef->KD * (YawTypeDef->YawError - YawTypeDef->YawLastError);

    if (YawTypeDef->KIOut > YawTypeDef->IntegralLimit)
    {
        YawTypeDef->KIOut = YawTypeDef->IntegralLimit;
    }
    else if (YawTypeDef->KIOut < -YawTypeDef->IntegralLimit)
    {
        YawTypeDef->KIOut = -YawTypeDef->IntegralLimit;
    }

    YawTypeDef->YawOutput = YawTypeDef->KPOut + YawTypeDef->KDOut + YawTypeDef->KIOut;
    YawTypeDef->YawOutput = 0.7f * YawTypeDef->YawOutput + 0.3f * YawTypeDef->YawLastOutput;
    if (YawTypeDef->YawOutput > YawTypeDef->MaxYawOutput)
    {
        YawTypeDef->YawOutput = YawTypeDef->MaxYawOutput;
    }
    else if (YawTypeDef->YawOutput < -YawTypeDef->MaxYawOutput)
    {
        YawTypeDef->YawOutput = -YawTypeDef->MaxYawOutput;
    }

    return YawTypeDef->YawOutput;
}

// 距离PID初始化函数
void Distance_PID_Init(void)
{
    // 假设已经定义了全局的Distance_PIDTypeDef类型变量Distance
    Distance.DistanceSetting = 0.0f;   // 初始设定值，可根据实际需求修改
    Distance.ControlPeriodSec = 0.01f; // 控制周期，与Yaw保持一致为0.01秒

    // PID参数初始化，可根据实际调试需求修改
    Distance.KP = -20.0f;
    Distance.KI = 0.0001f;
    Distance.KD = 0.5f;

    Distance.IntegralLimit = 100.0f;     // 积分限幅
    Distance.MaxDistanceOutput = 100.0f; // 输出最大值限制

    // 状态变量初始化
    Distance.DistanceMeasure = 0.0f;
    Distance.DistanceLastError = 0.0f;
    Distance.DistanceLastOutput = 0.0f;
    Distance.DistanceError = 0.0f;
    Distance.KPOut = 0.0f;
    Distance.KIOut = 0.0f;
    Distance.KDOut = 0.0f;
    Distance.DistanceOutput = 0.0f;

    // 绑定PID计算函数
    Distance.FunctionCalPID = Distance_PID_Calculate;
}

// 距离PID计算函数
float Distance_PID_Calculate(Distance_PIDTypeDef *pidTypeDef, float DistanceMeasure)
{
    // 更新测量值
    pidTypeDef->DistanceMeasure = DistanceMeasure;

    // 保存上一次的误差和输出
    pidTypeDef->DistanceLastError = pidTypeDef->DistanceError;
    pidTypeDef->DistanceLastOutput = pidTypeDef->DistanceOutput;

    // 计算当前误差
    pidTypeDef->DistanceError = pidTypeDef->DistanceSetting - pidTypeDef->DistanceMeasure;

    // 计算PID各项输出
    pidTypeDef->KPOut = pidTypeDef->KP * pidTypeDef->DistanceError;
    pidTypeDef->KIOut += pidTypeDef->KI * pidTypeDef->DistanceError * pidTypeDef->ControlPeriodSec;                                  // 积分项乘以控制周期
    pidTypeDef->KDOut = pidTypeDef->KD * (pidTypeDef->DistanceError - pidTypeDef->DistanceLastError) / pidTypeDef->ControlPeriodSec; // 微分项除以控制周期

    // 积分限幅
    if (pidTypeDef->KIOut > pidTypeDef->IntegralLimit)
    {
        pidTypeDef->KIOut = pidTypeDef->IntegralLimit;
    }
    else if (pidTypeDef->KIOut < -pidTypeDef->IntegralLimit)
    {
        pidTypeDef->KIOut = -pidTypeDef->IntegralLimit;
    }

    // 计算总输出并加入一阶低通滤波
    pidTypeDef->DistanceOutput = pidTypeDef->KPOut + pidTypeDef->KDOut + pidTypeDef->KIOut;
    pidTypeDef->DistanceOutput = 0.7f * pidTypeDef->DistanceOutput + 0.3f * pidTypeDef->DistanceLastOutput;

    // 输出限幅
    if (pidTypeDef->DistanceOutput > pidTypeDef->MaxDistanceOutput)
    {
        pidTypeDef->DistanceOutput = pidTypeDef->MaxDistanceOutput;
    }
    else if (pidTypeDef->DistanceOutput < -pidTypeDef->MaxDistanceOutput)
    {
        pidTypeDef->DistanceOutput = -pidTypeDef->MaxDistanceOutput;
    }

    return pidTypeDef->DistanceOutput;
}

// 计算到达目标点所需的偏航角(±180度)和距离
void Yaw_Distance_Calculate(float *Yaw_Expect, float *Distance_Expect, float X_Expect, float Y_Expect, float X_Current, float Y_Current)
{
    // 检查指针有效性
    if (Yaw_Expect == NULL || Distance_Expect == NULL)
        return;

    // 计算坐标差值
    float delta_x = X_Expect - X_Current; // X方向差值
    float delta_y = Y_Expect - Y_Current; // Y方向差值

    // 计算当前位置到目标位置的直线距离（勾股定理）
    *Distance_Expect = sqrtf(delta_x * delta_x + delta_y * delta_y);

    // 设定一个极小值作为接近目标的阈值
    const float epsilon = 0.001f;

    if (*Distance_Expect < epsilon)
    {
        // 已接近目标点，无需移动和转向
        *Distance_Expect = 0.0f;
        *Yaw_Expect = 0.0f; // 到达目标点时偏航角设为0
    }
    else
    {
        // 计算目标偏航角（弧度），再转换为角度
        *Yaw_Expect = atan2f(delta_y, delta_x) * 180.0f / (float)M_PI;

        // 将角度转换到±180度范围
        if (*Yaw_Expect > 180.0f)
        {
            *Yaw_Expect -= 360.0f;
        }
        else if (*Yaw_Expect < -180.0f)
        {
            *Yaw_Expect += 360.0f;
        }
    }
}
extern float Distance_Measure;
extern float yaw_angle;
extern PIDTypeDef MotorPID[2];
float Yaw_Expect1, Distance_Expect1, X_Current1, Y_Current1;
float Yaw_Expect1, Distance_Expect1;
// 1. 关键：用static修饰，确保变量在函数多次调用间保持状态（不被重置）
static float X_Current1 = 0.0f;
static float Y_Current1 = 0.0f;
static int16_t Flag = 0;
static int16_t Flag_Cal = 0;
extern int32_t Encoder_Interral[2];
extern float yaw_Init;
void LED_Flash(int times)
{
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    osDelay(times);
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    osDelay(times);
}
void LED_Blink(int times)
{
    while (times-- > 0)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        osDelay(200);
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        osDelay(200);
    }
}

int e = 594;
void Turn_90_Right(void)
{
    const int target_pulses = e;                    // 目标脉冲数（根据你的硬件实际调整，原e替换为具体值）
    int current_pulses = fabs(Encoder_Interral[0]); // 当前脉冲（左电机计数）

    // 1. 偏差计算
    int error = target_pulses - current_pulses; // 目标-当前：偏差为正表示未转够，需继续转

    // 2. PID参数（可根据实际效果微调）
    const float Kp = 0.5f; // 比例系数（原有，保证响应速度）
    const float Ki = 0.1f; // 积分系数（新增，消除静态误差，不宜过大）
    const float Kd = 0.1f; // 微分系数（原有，抑制超调）

    // 3. 静态变量：保存历史偏差（微分用）、积分累计（积分用）
    static int last_error = 0;     // 上一次偏差（微分计算）
    static int integral = 0;       // 积分累计（新增，累加偏差以消除静差）
    const int integral_limit = 60; // 积分限幅（新增，防止积分饱和导致超调）

    // 4. 积分项计算：累加偏差，并限制最大/最小值（避免积分饱和）
    integral += error;
    if (integral > integral_limit)
        integral = integral_limit; // 上限：避免积分过大导致超调
    else if (integral < -integral_limit)
        integral = -integral_limit; // 下限：防止反向积分干扰

    // 5. PID总输出 = 比例项 + 积分项 + 微分项
    float output = Kp * error + Ki * integral + Kd * (error - last_error);

    // 6. 输出限幅（与原有一致，防止电机转速过大）
    if (output > 30)
        output = 30;
    if (output < -30)
        output = -30;

    // 7. 差速转向：右转向→左电机正转，右电机反转（原有逻辑不变）
    MotorPID[0].RPMSetting = output;
    MotorPID[1].RPMSetting = -output;

    // 8. 保存历史偏差（供下次微分计算）
    last_error = error;

    // 9. 转向完成判断：脉冲达标后停止电机，并重置积分（避免下次调用干扰）
    if (current_pulses >= target_pulses)
    {
        MotorPID[0].RPMSetting = 0;
        MotorPID[1].RPMSetting = 0;
        integral = 0;   // 重置积分：确保下次调用时积分从0开始
        last_error = 0; // 重置历史偏差：避免残留偏差影响下次转向
    }
}
void Turn_180_Right(void)
{
    const int target_pulses = 2 * e;                // 目标脉冲数（根据你的硬件实际调整，原e替换为具体值）
    int current_pulses = fabs(Encoder_Interral[0]); // 当前脉冲（左电机计数）

    // 1. 偏差计算
    int error = target_pulses - current_pulses; // 目标-当前：偏差为正表示未转够，需继续转

    // 2. PID参数（可根据实际效果微调）
    const float Kp = 0.5f; // 比例系数（原有，保证响应速度）
    const float Ki = 0.1f; // 积分系数（新增，消除静态误差，不宜过大）
    const float Kd = 0.1f; // 微分系数（原有，抑制超调）

    // 3. 静态变量：保存历史偏差（微分用）、积分累计（积分用）
    static int last_error = 0;     // 上一次偏差（微分计算）
    static int integral = 0;       // 积分累计（新增，累加偏差以消除静差）
    const int integral_limit = 60; // 积分限幅（新增，防止积分饱和导致超调）

    // 4. 积分项计算：累加偏差，并限制最大/最小值（避免积分饱和）
    integral += error;
    if (integral > integral_limit)
        integral = integral_limit; // 上限：避免积分过大导致超调
    else if (integral < -integral_limit)
        integral = -integral_limit; // 下限：防止反向积分干扰

    // 5. PID总输出 = 比例项 + 积分项 + 微分项
    float output = Kp * error + Ki * integral + Kd * (error - last_error);

    // 6. 输出限幅（与原有一致，防止电机转速过大）
    if (output > 30)
        output = 30;
    if (output < -30)
        output = -30;

    // 7. 差速转向：右转向→左电机正转，右电机反转（原有逻辑不变）
    MotorPID[0].RPMSetting = output;
    MotorPID[1].RPMSetting = -output;

    // 8. 保存历史偏差（供下次微分计算）
    last_error = error;

    // 9. 转向完成判断：脉冲达标后停止电机，并重置积分（避免下次调用干扰）
    if (current_pulses >= target_pulses)
    {
        MotorPID[0].RPMSetting = 0;
        MotorPID[1].RPMSetting = 0;
        integral = 0;   // 重置积分：确保下次调用时积分从0开始
        last_error = 0; // 重置历史偏差：避免残留偏差影响下次转向
    }
}
void Turn_90_Left(void)
{
    const int target_pulses = e - 15;               // 目标脉冲数（根据你的硬件实际调整，原e替换为具体值）
    int current_pulses = fabs(Encoder_Interral[0]); // 当前脉冲（左电机计数）

    // 1. 偏差计算
    int error = target_pulses - current_pulses; // 目标-当前：偏差为正表示未转够，需继续转

    // 2. PID参数（可根据实际效果微调）
    const float Kp = 0.5f; // 比例系数（原有，保证响应速度）
    const float Ki = 0.1f; // 积分系数（新增，消除静态误差，不宜过大）
    const float Kd = 0.1f; // 微分系数（原有，抑制超调）

    // 3. 静态变量：保存历史偏差（微分用）、积分累计（积分用）
    static int last_error = 0;     // 上一次偏差（微分计算）
    static int integral = 0;       // 积分累计（新增，累加偏差以消除静差）
    const int integral_limit = 60; // 积分限幅（新增，防止积分饱和导致超调）

    // 4. 积分项计算：累加偏差，并限制最大/最小值（避免积分饱和）
    integral += error;
    if (integral > integral_limit)
        integral = integral_limit; // 上限：避免积分过大导致超调
    else if (integral < -integral_limit)
        integral = -integral_limit; // 下限：防止反向积分干扰

    // 5. PID总输出 = 比例项 + 积分项 + 微分项
    float output = Kp * error + Ki * integral + Kd * (error - last_error);

    // 6. 输出限幅（与原有一致，防止电机转速过大）
    if (output > 30)
        output = 30;
    if (output < -30)
        output = -30;

    // 7. 差速转向：右转向→左电机正转，右电机反转（原有逻辑不变）
    MotorPID[0].RPMSetting = -output;
    MotorPID[1].RPMSetting = output;

    // 8. 保存历史偏差（供下次微分计算）
    last_error = error;

    // 9. 转向完成判断：脉冲达标后停止电机，并重置积分（避免下次调用干扰）
    if (current_pulses >= target_pulses)
    {
        MotorPID[0].RPMSetting = 0;
        MotorPID[1].RPMSetting = 0;
        integral = 0;   // 重置积分：确保下次调用时积分从0开始
        last_error = 0; // 重置历史偏差：避免残留偏差影响下次转向
    }
}
// 先定义转向类型枚举，明确每个阶段需要的转向动作
typedef enum
{
    TURN_NONE,     // 无转向（初始直行前）
    TURN_90_RIGHT, // 右转90°（调用Turn_90_Right）
    TURN_90_LEFT,  // 左转90°（调用Turn_90_Left）
    TURN_180_RIGHT // 右转180°（调用Turn_180_Right）
} Turn_Type;

void Xunhang3(struct Places_Type places[8])
{
    // 1. 全局变量与参数定义（修正：明确脉冲数，90度转向525，180度为其2倍）
    static uint8_t Final_Yaw_Adjust = 0;            // 最终回正标志
    static uint8_t Final_Turn_Done = 0;             // 最终转向完成标志
    const int TURN_90_PULSES = e;                   // 90度转向目标脉冲数（核心参数）
    const int TURN_180_PULSES = 2 * TURN_90_PULSES; // 180度=2×90度脉冲

    // 核心1：重新定义路径转向逻辑，确保第一圈顺时针，第二圈逆时针
    // 关键修正：Flag4的转向类型和后续转向衔接，实现180度转向后逆时针
    typedef struct
    {
        float target_dist;   // 直行距离（不变）
        Turn_Type turn_type; // 转向类型（重点修正）
    } Encoder_Path;

    Encoder_Path encoder_path[8] = {
        // 第一圈：顺时针矩形（原逻辑正确）
        {0.5f, TURN_NONE},     // Flag0：(0,0)→(0.5,0) 初始方向直行（X正）
        {0.3f, TURN_90_RIGHT}, // Flag1：右转90°（面向Y正）→(0.5,0.3)
        {0.5f, TURN_90_RIGHT}, // Flag2：右转90°（面向X负）→(0,0.3)
        {0.3f, TURN_90_RIGHT}, // Flag3：右转90°（面向Y负）→回到(0,0)（第一圈结束）

        // 第二圈：逆时针矩形（核心修正区）
        {0.3f, TURN_180_RIGHT}, // Flag4：从Y负方向右转180°→面向Y正（切换为逆时针起点）
        {0.5f, TURN_90_LEFT},   // Flag5：左转90°（面向X正）→(0.5,0.3)
        {0.3f, TURN_90_LEFT},   // Flag6：左转90°（面向Y负）→(0.5,0)
        {0.5f, TURN_90_LEFT}    // Flag7：左转90°（面向X负）→回到(0,0)（第二圈结束）
    };

    // 核心2：巡航状态机（不变，确保阶段正确切换）
    typedef enum
    {
        STAGE_TURN_PREP,  // 转向准备（重置编码器）
        STAGE_TURN_EXEC,  // 执行转向
        STAGE_GO_STRAIGHT // 直行
    } Cruise_Stage;
    static Cruise_Stage curr_stage = STAGE_TURN_PREP;

    // 2. 所有点位完成：最终回正（修正：确保回初始方向）
    if (Flag >= 8)
    {
        if (Final_Yaw_Adjust == 0)
        {
            Encoder_Interral[0] = 0;
            Encoder_Interral[1] = 0;
            Final_Yaw_Adjust = 1;
            Final_Turn_Done = 0;
        }

        // 最终从X负方向转回初始X正方向（需右转180°）
        if (Final_Yaw_Adjust == 1 && Final_Turn_Done == 0)
        {
            Turn_180_Right();
            if (fabs(Encoder_Interral[0]) >= TURN_180_PULSES)
            {
                MotorPID[0].RPMSetting = 0;
                MotorPID[1].RPMSetting = 0;
                Final_Turn_Done = 1;
            }
        }
        return;
    }

    // 3. 状态机1：转向准备（修正：根据转向类型设置目标脉冲）
    if (curr_stage == STAGE_TURN_PREP)
    {
        if (Flag_Cal == 0)
        {
            Encoder_Interral[0] = 0; // 每次转向必清零编码器（关键，避免累计错误）
            Encoder_Interral[1] = 0;
            Distance_Measure = 0.0f;
            Flag_Cal = 1;

            // Flag0无转向，直接直行
            if (encoder_path[Flag].turn_type == TURN_NONE)
            {
                curr_stage = STAGE_GO_STRAIGHT;
                return;
            }

            curr_stage = STAGE_TURN_EXEC;
        }
    }

    // 4. 状态机2：执行转向（修正：根据转向类型判断完成条件）
    if (curr_stage == STAGE_TURN_EXEC)
    {
        // 调用对应转向函数
        switch (encoder_path[Flag].turn_type)
        {
        case TURN_90_RIGHT:
            Turn_90_Right();
            break;
        case TURN_90_LEFT:
            Turn_90_Left();
            break;
        case TURN_180_RIGHT:
            Turn_180_Right();
            break;
        default:
            break;
        }

        // 修正：根据转向类型判断脉冲是否达标（90度用TURN_90_PULSES，180度用TURN_180_PULSES）
        int target = (encoder_path[Flag].turn_type == TURN_180_RIGHT) ? TURN_180_PULSES : TURN_90_PULSES;

        if (fabs(Encoder_Interral[0]) >= target || fabs(Encoder_Interral[1]) >= target - 15)
        {
            MotorPID[0].RPMSetting = 0;
            MotorPID[1].RPMSetting = 0;
            curr_stage = STAGE_GO_STRAIGHT;
        }
    }

    // 5. 状态机3：执行直行（不变，确保距离正确）
    if (curr_stage == STAGE_GO_STRAIGHT)
    {
        MotorPID[0].RPMSetting = -50; // 直行速度（保持你的设置）
        MotorPID[1].RPMSetting = -50;

        if (fabs(Distance_Measure - encoder_path[Flag].target_dist) < 0.1f)
        {
            MotorPID[0].RPMSetting = 0;
            MotorPID[1].RPMSetting = 0;
            LED_Blink(2);

            // 切换到下一个点位
            Flag++;
            X_Current1 = places[Flag - 1].x;
            Y_Current1 = places[Flag - 1].y;
            Flag_Cal = 0;
            curr_stage = STAGE_TURN_PREP;
        }
    }
}
