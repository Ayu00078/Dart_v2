/*
 * 仅供主机集成测试使用。应用、状态机、串口解析和日志导出编译生产代码；
 * 本文件以确定性假 HAL 模拟时间、PWM、UART、按钮以及可注入的外设故障。
 */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "imu_task.h"
#include "bit_open_control.h"
#include "flight_config.h"
#include "openmv_task.h"
#include "tim.h"
#include "usart.h"

TIM_HandleTypeDef htim2={TIM2},htim3,htim4;
UART_HandleTypeDef huart2={USART2},huart6={USART6};
SPI_HandleTypeDef hspi1;
HostDwt host_dwt;
static IMU_Status imu;
static uint32_t tick,beep_at[16];
static unsigned beeps[16],nb,starts,stops,fail_start,fail_stop;
static int button,rx_fail,rx_calls,tx_busy,invalid_config,imu_started;
static char wire[65536];
static size_t used;
static jmp_buf escape;
uint32_t HAL_GetTick(void) { return tick; }
static void HAL_Delay(unsigned ms) { tick+=ms; }
void mock_compare(TIM_HandleTypeDef *t,int ch,unsigned v)
{
  /* 保存定时器比较值；TIM4 还记录蜂鸣器提示的虚拟时刻和输出状态。 */
  if(t==&htim4) { assert(nb<16); beep_at[nb]=tick; beeps[nb++]=v; }
  t->compare[ch]=v;
}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,int ch)
{
  /* fail_start 用于定位启动阶段；普通舵机 PWM 只允许在预定时刻开始。 */
  if(t==&htim4) return fail_start==7?HAL_ERROR:HAL_OK;
  assert(tick==450 && !rx_calls && !imu_started);
  return ++starts==fail_start?HAL_ERROR:HAL_OK;
}
int HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *t) { return fail_start==5?HAL_ERROR:HAL_OK; }
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t,int ch) { return ++stops==fail_stop?HAL_ERROR:HAL_OK; }
static int HAL_GPIO_ReadPin(int port,int pin) { return button; }
static void HAL_GPIO_WritePin(int port,int pin,int v)
{ assert(pin==GPIO_PIN_0 && v==GPIO_PIN_SET); longjmp(escape,2); }
static int HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,int n)
{
  /* 注入中断接收启动错误，并模拟成功后 HAL 进入 BUSY_RX 状态。 */
  rx_calls++;
  if(rx_fail) { rx_fail--; return HAL_ERROR; }
  h->RxState=HAL_UART_STATE_BUSY_RX;
  return HAL_OK;
}
static int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *p,int n)
{
  /* tx_busy 可注入忙状态；成功发送的数据累加到 wire 供协议断言读取。 */
  if(tx_busy) { tx_busy--; return HAL_BUSY; }
  assert(used+n<sizeof(wire)); memcpy(wire+used,p,n); used+=n; wire[used]=0;
  return HAL_OK;
}
void IMU_Init(SPI_HandleTypeDef *spi) { assert(rx_calls==1 && tick==450); imu_started++; }
uint8_t IMU_SetInstallMatrix(const float m[3][3]) { return fail_start!=8; }
const IMU_Status *IMU_GetStatus(void) { return &imu; }
uint8_t IMU_CopyLatest(IMU_Sample *s) { return 0; }
void IMU_SetFlightMode(uint8_t mode) {}
void IMU_OnDataReady(uint16_t pin) {}
void OpenMV_UART_RxCpltCallback(void) {}
void OpenMV_UART_TxCpltCallback(void) {}
void OpenMV_UART_ErrorCallback(void) {}
const OpenMV_Status *OpenMV_GetStatus(void) { return NULL; }
uint8_t BitOpenControl_Init(BitOpenControl *c) { return fail_start!=9; }
void BitOpenControl_Reset(BitOpenControl *c) {}
void BitOpenControl_GetLogData(const BitOpenControl *c,BitOpenControlLog *d) { memset(d,0,sizeof(*d)); }
void BitOpenControl_ObservePrelaunch(BitOpenControl *c,const IMU_Sample *s) {}
uint8_t BitOpenControl_Update(BitOpenControl *c,const IMU_Sample *s,
                             uint32_t ms,float dt,uint8_t w,float f[4])
{ (void)c;(void)s;(void)ms;(void)dt;(void)w;(void)f; assert(0); return 0; }
static void load(FlightConfig *cfg)
{
  FlightConfig_LoadExample(cfg);
  /* 默认用生产配置；只有 invalid_config 场景显式清除标定标志。 */
  if(invalid_config) cfg->calibrated=0U;
}
#define FlightConfig_LoadExample load
/* 主机白盒测试直接编译模块；中断入口、串口和状态机均使用生产代码。 */
#include "console.c"
#include "buzzer.c"
#include "power.c"
#include "battery.c"
#include "log_export.c"
#include "telemetry.c"
#include "flight_runtime.c"
#include "flight_command.c"
#include "dart_app.c"
void IMU_Task(void) {}
void Error_Handler(void) { Flight_Fatal(); longjmp(escape,1); }

static uint16_t expected_f3_pulse(ServoPosition position)
{
  uint32_t us,low,high;
  /* 与实际入口一致：F3 绝对脉宽宏值先按该路中点派生的范围钳位，再与 applied 比较。 */
  if(position==SERVO_RIGHT_UP)
  { us=SERVO_F3_RU_PULSE_US; low=SERVO_PWM_RU_MIN_US; high=SERVO_PWM_RU_MAX_US; }
  else if(position==SERVO_LEFT_UP)
  { us=SERVO_F3_LU_PULSE_US; low=SERVO_PWM_LU_MIN_US; high=SERVO_PWM_LU_MAX_US; }
  else if(position==SERVO_LEFT_DOWN)
  { us=SERVO_F3_LD_PULSE_US; low=SERVO_PWM_LD_MIN_US; high=SERVO_PWM_LD_MAX_US; }
  else
  { us=SERVO_F3_RD_PULSE_US; low=SERVO_PWM_RD_MIN_US; high=SERVO_PWM_RD_MAX_US; }
  if(us<low) us=low;
  if(us>high) us=high;
  return (uint16_t)us;
}
static void check_f3_applied(void)
{
  uint16_t pulse[SERVO_COUNT]; uint8_t i;
  /* 排队后跨两次 TIM2 帧边界才成为 applied；四路必须同批到达预设值。 */
  HAL_TIM_PeriodElapsedCallback(&htim2);
  HAL_TIM_PeriodElapsedCallback(&htim2);
  ServoControl_GetApplied(pulse,0,0);
  for(i=0U;i<SERVO_COUNT;i++) assert(pulse[i]==expected_f3_pulse((ServoPosition)i));
}

static void send_bytes(const char *p)
{
  while(*p) { huart2.RxState=0; rx_byte=*p++; HAL_UART_RxCpltCallback(&huart2); }
}
static void command(const char *p)
{
  /* 通过生产 HAL 接收回调提交完整命令，再调用生产命令轮询器解析。 */
  used=0; wire[0]=0; send_bytes(p); send_bytes("\r\n"); FlightCommand_Poll();
  HAL_UART_TxCpltCallback(&huart2);
}
static void shutdown(void)
{
  /* 推进虚拟时间模拟按键按下、松开和长按关机；退出由 longjmp 捕获。 */
  button=1; PollPower(); assert(power_button_state==POWER_WAIT_START_RELEASE);
  button=0; PollPower(); button=1; PollPower();
  tick+=POWER_OFF_HOLD_MS; PollPower(); button=0; PollPower();
  tick+=POWER_OFF_RELEASE_MS-1; PollPower(); tick++;
  if(!setjmp(escape)) { PollPower(); assert(0); }
}
static void start(void)
{
  /* 将 Error_Handler 的退出转成场景可检查的控制流，便于覆盖启动失败。 */
  if(!setjmp(escape)) DartApp_Init();
}
static void origin(void)
{
  IMU_Sample sample={0};
  sample.time_us=975000; sample.flags=IMU_FLAG_VALID;
  Telemetry_Record(&sample,3,0,&bit_open_control,0); FlightLog_Trigger();
  flight_state=4; launch_tick=tick=1000; launch_time_us=1000000;
  Flight_Run(tick); assert(FlightLog_Count()==2);
}
static void finish(unsigned delay)
{
  /* 检查结束命令幂等、定时器回调不会重复停机，以及尾段延迟冻结日志。 */
  tick+=delay; command("disarm"); Flight_Run(tick);
  assert(flight_state==6 && finish_tick==tick && stops==4);
  command("disarm"); tick++; command("disarm");
  HAL_TIM_PeriodElapsedCallback(&htim2);
  assert(stops==4 && finish_tick==tick-1);
  tick+=498; Flight_Run(tick); assert(!FlightLog_IsFrozen());
  Flight_Run(++tick); assert(FlightLog_IsFrozen());
}
static void export_csv(void)
{
  /* 逐次触发发送完成回调，驱动异步 CSV 导出直至结束标记出现。 */
  unsigned limit=300;
  command("0"); assert(log_csv_active); tx_busy=1;
  LogExport_Poll(); assert(!used && !log_csv_stage);
  while(log_csv_active && --limit) { LogExport_Poll(); HAL_UART_TxCpltCallback(&huart2); }
  assert(limit && strstr(wire,"CSV_END,"));
}
static void check_recovery(void)
{
  /* 覆盖活动导出时拒绝清除、取消导出、UART 接收重试和重导内容一致。 */
  char before[8192];
  unsigned n=FlightLog_Count();
  export_csv(); assert(used<sizeof(before)); strcpy(before,wire);
  command("0"); LogExport_Poll(); assert(tx_busy_flag);
  HAL_UART_TxCpltCallback(&huart2); command("log clear");
  assert(log_csv_active && FlightLog_Count()==n && !used);
  command("log cancel"); LogExport_Poll(); assert(strstr(wire,"CSV_CANCELLED"));
  HAL_UART_TxCpltCallback(&huart2);
  command("log begin"); command("log clear"); assert(strstr(wire,"EXPORT_ACTIVE"));
  command("log cancel");
  send_bytes("log cl"); huart2.RxState=0; rx_fail=2; HAL_UART_ErrorCallback(&huart2);
  assert(rx_retry && rx_discard && !rx_count && rx_fail==1);
  tick+=9; Console_Poll(LogExport_Active()); assert(rx_fail==1 && strstr(wire,"ERR UART_RX"));
  HAL_UART_TxCpltCallback(&huart2);
  tick++; Console_Poll(LogExport_Active()); assert(rx_retry && !rx_fail);
  HAL_UART_TxCpltCallback(&huart2);
  tick+=10; Console_Poll(LogExport_Active()); assert(!rx_retry);
  command("ear"); assert(!used && !rx_discard && !command_ready);
  send_bytes("log clear\r"); huart2.ErrorCode=1; send_bytes("\n");
  assert(!command_ready); HAL_UART_ErrorCallback(&huart2); huart2.ErrorCode=0;
  send_bytes("\r\n"); assert(!rx_discard);
  export_csv(); assert(!strcmp(before,wire));
  command("log info"); fwrite(wire,1,used,stdout); fwrite(before,1,strlen(before),stdout);
}
int main(int argc,char **argv)
{
  /* 命令行参数选择一个场景；pN 表示第 N 个启动步骤失败。 */
  const char *mode=argv[1]; unsigned i;
  const float pending[4]={0};
#ifdef _WIN32
  _setmode(_fileno(stdout),_O_BINARY);
#endif
  invalid_config=!strncmp(mode,"uncalibrated",12);
  /* pN 逐级验证初始化失败；uncalibrated 场景显式构造无效配置。 */
  if(mode[0]=='p') { fail_start=mode[1]-'0'; fail_stop=2; if(fail_start==6) rx_fail=1; }
  start();
  if(fail_start>=7) {
    assert(flight_state==7 && !starts && !stops && !rx_calls && !imu_started);
    assert(nb==(fail_start==7?1:4)); shutdown();
    assert(nb==(fail_start==7?1:5) && !stops); return 0;
  }
  assert(nb==4 && beep_at[0]==0 && beep_at[1]==150 && beep_at[2]==300 && beep_at[3]==450);
  assert(beeps[0]==20 && !beeps[1] && beeps[2]==20 && !beeps[3]);
  if(mode[0]=='p') {
    assert(!imu_started && flight_state==7 && stops==4);
    command("status"); assert(strstr(wire,"error:1") && strstr(wire,"stop:FAILED")); return 0;
  }
  assert(imu_started==1);
  if(!strcmp(mode,"fault")) {
    fail_stop=1; imu.state=IMU_STATE_ERROR; Flight_Run(tick); Power_UpdateBuzzer(tick);
    assert(!beeps[4] && stops==4); command("status");
    assert(strstr(wire,"state:7 error:2") && strstr(wire,"stop:FAILED")); return 0;
  }
  if(!strcmp(mode,"shutdown")) {
    fail_stop=3; tx_busy_flag=1; shutdown(); assert(stops==4); tx_busy_flag=0;
    command("status"); assert(strstr(wire,"stop:FAILED")); return 0;
  }
  imu.state=IMU_STATE_CALIBRATING; Flight_Run(900); Power_UpdateBuzzer(900);
  assert(flight_state==1 && !beeps[4]);
  imu.state=IMU_STATE_RUNNING; tick=UINT32_MAX-1000; Flight_Run(tick); assert(flight_state==2);
  if(!strcmp(mode,"status")) {
    /* 生产默认配置已标定：四路 PWM 启动，状态报告 CALIBRATED。 */
    command("status");
    assert(strstr(wire,"config:CALIBRATED") && starts==4); return 0;
  }
  if(!strcmp(mode,"manual")) {
    command("5");
    assert(!strcmp(wire,"ok\r\n") && flight_state==FLIGHT_STATE_WAIT_LAUNCH && arm_beep_active && starts==4);
    check_f3_applied();
    return 0;
  }
  if(!strcmp(mode,"bench_pulses")) {
    /* 四个合法位置命令在默认 BENCH 状态均接受，不会重复启动 PWM。 */
    static const char *const names[]={"RU","LU","LD","RD"};
    const unsigned centers[]={SERVO_PWM_RU_CENTER_US,SERVO_PWM_LU_CENTER_US,
                              SERVO_PWM_LD_CENTER_US,SERVO_PWM_RD_CENTER_US};
    char cmd[24];
    for(i=0;i<sizeof(names)/sizeof(names[0]);i++) {
      /* 使用各路自己的中点作为合法脉宽，调参后测试随宏同步生效。 */
      snprintf(cmd,sizeof(cmd),"%s %u",names[i],centers[i]);
      command(cmd);
      assert(!strcmp(wire,"ok\r\n") && flight_state==FLIGHT_STATE_BENCH);
      assert(starts==4 && !arm_beep_active);
    }
    return 0;
  }
  if(!strcmp(mode,"uncalibrated")) {
    /* 无效配置由本场景显式构造；手动、台架和自动布防均应被门控拒绝。 */
    command("status");
    assert(strstr(wire,"CONFIG_UNCALIBRATED") && !starts);
    command("5");
    assert(!strcmp(wire,"error\r\n") && flight_state==FLIGHT_STATE_BENCH);
    {
      char cmd[24];
      snprintf(cmd,sizeof(cmd),"RU %u",(unsigned)SERVO_PWM_RU_CENTER_US);
      command(cmd);
    }
    assert(!strcmp(wire,"error\r\n") && !starts);
    tick+=3000; Flight_Run(tick);
    assert(auto_arm_attempted && flight_state==FLIGHT_STATE_BENCH && !starts);
    return 0;
  }
  if(!strcmp(mode,"auto") || !strcmp(mode,"cancel")) {
    /* 默认标定配置等满自动布防延迟后进入 F3；取消路径留在 BENCH。 */
    tick+=2999; Flight_Run(tick); assert(!auto_arm_attempted && flight_state==2);
    if(mode[0]=='c') command("disarm");
    tick++; Flight_Run(tick); Flight_Run(tick); Flight_Run(tick+1);
    assert(auto_arm_attempted);
    assert(flight_state==(!strcmp(mode,"auto")?FLIGHT_STATE_WAIT_LAUNCH:FLIGHT_STATE_BENCH));
    if(!strcmp(mode,"auto")) check_f3_applied();
    for(i=0;i<4;i++) { Power_UpdateBuzzer(tick+i*150); assert(beeps[5+i]==(!strcmp(mode,"auto") && !(i%2)?40:0)); }
    return 0;
  }
  if(!strcmp(mode,"rx")) {
    /* UART 接收重试失败时丢弃残缺行，不能把后续字节拼成伪命令。 */
    send_bytes("log cl"); rx_fail=1; send_bytes("e");
    assert(rx_discard && !rx_count && !command_ready);
    tick+=10; Console_Poll(LogExport_Active()); assert(!rx_retry && strstr(wire,"ERR UART_RX"));
    HAL_UART_TxCpltCallback(&huart2); command("ar"); assert(!used);
    command("status"); assert(strstr(wire,"state:2")); return 0;
  }
  if(!strcmp(mode,"tx")) {
    /* TX 忙或 UART 错误期间维持占用标志，避免覆盖尚未发送的缓冲区。 */
    send_bytes("status\r\n"); FlightCommand_Poll(); assert(tx_busy_flag);
    HAL_UART_ErrorCallback(&huart2); assert(tx_busy_flag);
    assert(!Console_Send((const uint8_t *)"ok",2));
    assert(!memcmp(wire,uart_tx_buffer,used)); HAL_UART_TxCpltCallback(&huart2); return 0;
  }
  if(!strcmp(mode,"overflow")) {
    /* 超长命令行被丢弃，下一条完整 status 命令仍能正常解析。 */
    for(i=0;i<96;i++) send_bytes("x"); send_bytes("\r\n"); command("status");
    assert(uart_overflow_pending && strstr(wire,"state:2")); return 0;
  }
  if(!strcmp(mode,"bench")) {
    /* 台架导出要求冻结日志且含有飞行记录；清除操作只允许执行一次。 */
    FlightLogRecord r={0}; r.state_flags=3; FlightLog_Append(&r);
    command("0"); assert(strstr(wire,"LOG_NOT_FROZEN"));
    FlightLog_Freeze(3); command("0"); assert(strstr(wire,"NO_FLIGHT"));
    command("log clear"); assert(!FlightLog_IsFrozen() && !FlightLog_Count());
    command("log clear"); assert(strstr(wire,"error"));
  }
  if(!strcmp(mode,"wrap")) {
    /* launch_tick 跨越 uint32_t 回绕，时限仍应按无符号差值正确判断。 */
    flight_state=5; FlightLog_Trigger(); launch_tick=UINT32_MAX-3800;
    Flight_Run(launch_tick+3999U); assert(!stops);
    Flight_Run(launch_tick+4000U); assert(stops==4 && flight_state==6);
    Flight_Run(launch_tick+4499U); assert(!FlightLog_IsFrozen());
    Flight_Run(launch_tick+4500U); assert(FlightLog_IsFrozen()); return 0;
  }
  assert(ServoControl_Publish(pending)); origin();
  if(!strcmp(mode,"display")) {
    /* 检查状态查询、调试遥测角度换算以及结束状态 CSV/PWM 尾记录。 */
    imu.error=1; flight_error=FLIGHT_ERROR_ACCEL_OVERLOAD;
    flight_state=5; command("disarm"); Flight_Run(tick); command("status");
    for(i=0;i<3;i++) {
      /* 三个轴取不同的量级和符号，避免串口字段互换或漏写负号时测试仍然通过。 */
      float sign=1.0f-(float)i;
      imu.roll_deg=-12.5f*sign;
      imu.pitch_deg=37.5f*sign;
      imu.yaw_deg=-9.5f*sign;
      tick+=200;
      Telemetry_Debug(tick,Flight_State(),0); HAL_UART_TxCpltCallback(&huart2);
    }
    fwrite(wire,1,used,stdout); Flight_Run(tick); export_csv(); fwrite(wire,1,used,stdout); return 0;
  }
  if(!strcmp(mode,"map")) {
    /* 四个不同的脉宽同时检查定时器通道和日志槽位，避免日志正确但引脚写反。 */
    uint16_t pulse[SERVO_COUNT];
    FlightLogRecord record={0}; char csv[256]; uint16_t csv_length;
    const unsigned ru=SERVO_PWM_RU_CENTER_US+22U, lu=SERVO_PWM_LU_CENTER_US+11U;
    const unsigned ld=SERVO_PWM_LD_CENTER_US+33U, rd=SERVO_PWM_RD_CENTER_US+44U;
    char cmd[24], expected[48];
    flight_state=FLIGHT_STATE_BENCH;
    /* 旧数字通道语法一律拒绝；合法脉宽以各路中点加不同偏移构造，随宏调参同步。 */
    snprintf(cmd,sizeof(cmd),"1 %u",(unsigned)SERVO_PWM_RU_CENTER_US);
    command(cmd); assert(!strcmp(wire,"error\r\n"));
    snprintf(cmd,sizeof(cmd),"LU %u",lu); command(cmd); assert(!strcmp(wire,"ok\r\n"));
    HAL_TIM_PeriodElapsedCallback(&htim2); HAL_TIM_PeriodElapsedCallback(&htim2);
    snprintf(cmd,sizeof(cmd),"RU %u",ru); command(cmd); assert(!strcmp(wire,"ok\r\n"));
    HAL_TIM_PeriodElapsedCallback(&htim2); HAL_TIM_PeriodElapsedCallback(&htim2);
    snprintf(cmd,sizeof(cmd),"LD %u",ld); command(cmd); assert(!strcmp(wire,"ok\r\n"));
    HAL_TIM_PeriodElapsedCallback(&htim2); HAL_TIM_PeriodElapsedCallback(&htim2);
    snprintf(cmd,sizeof(cmd),"RD %u",rd); command(cmd); assert(!strcmp(wire,"ok\r\n"));
    HAL_TIM_PeriodElapsedCallback(&htim2); HAL_TIM_PeriodElapsedCallback(&htim2);
    assert(htim3.compare[TIM_CHANNEL_1]==ru); /* RU: PA6 */
    assert(htim2.compare[TIM_CHANNEL_2]==lu); /* LU: PA1 */
    assert(htim2.compare[TIM_CHANNEL_1]==ld); /* LD: PA0 */
    assert(htim3.compare[TIM_CHANNEL_2]==rd); /* RD: PA7 */
    ServoControl_GetApplied(pulse,0,0);
    assert(pulse[SERVO_RIGHT_UP]==ru && pulse[SERVO_LEFT_UP]==lu &&
           pulse[SERVO_LEFT_DOWN]==ld && pulse[SERVO_RIGHT_DOWN]==rd);
    memcpy(record.applied_pulse_us,pulse,sizeof(pulse));
    record.state_flags=(uint8_t)(FLIGHT_STATE_LAUNCH_GUARD | (1U<<3));
    record.time_us=100U;
    assert(FlightLogCsv_FormatRow(&record,0U,0U,csv,sizeof(csv),&csv_length));
    snprintf(expected,sizeof(expected),",%u,%u,%u,%u,",ru,lu,ld,rd);
    assert(strstr(csv,expected)!=NULL);
    printf("CSV_BEGIN,1,100\r\n%s",FLIGHT_LOG_CSV_HEADER);
    fwrite(csv,1,csv_length,stdout);
    printf("CSV_END,1\r\n");
    return 0;
  }
  if(!strcmp(mode,"missing")) {
    /* 加入 IMU 序号缺口和量化裁剪，核对日志仍连续且缺失标志可追溯。 */
    FlightLog_NoteQuantizationClip();
    Flight_Run(tick+25); imu.state=IMU_STATE_ERROR; imu.accel_overload=1;
    Flight_Run(tick+80);
    for(i=1;i<=20;i++) Flight_Run(tick+80+i*25);
    assert(FlightLog_IsFrozen() && FlightLog_Count()==24 && stops==4);
    check_recovery(); return 0;
  }
  if(!strcmp(mode,"overload")) {
    fail_stop=1; imu.accel_overload=1; tx_busy_flag=1; Flight_Run(tick+80); tx_busy_flag=0;
    assert(flight_state==6 && flight_error==7 && stops==4); command("status");
    assert(strstr(wire,"error:7") && strstr(wire,"stop:FAILED"));
    Flight_Run(tick+580); assert(FlightLog_IsFrozen()); export_csv();
    fwrite(wire,1,used,stdout); return 0;
  }
  if(!strcmp(mode,"history")) {
    flight_error=FLIGHT_ERROR_SERVO;
    finish(1); command("status"); assert(strstr(wire,"error:5") && strstr(wire,"stop:OK")); return 0;
  }
  if(mode[0]=='5') flight_state=5;
  finish(mode[1]=='1'?1:0); assert(!ServoControl_Publish(pending));
  if(!strcmp(mode,"direct")) { check_recovery(); return 0; }
  if(!strncmp(mode,"clear",5)) {
    tick+=mode[5]=='1'?25:0; command("log clear"); assert(!FlightLog_Count());
    for(i=0;i<3;i++) {
      Flight_Run(tick); command("log info"); assert(strstr(wire,"count:0 frozen:0"));
      command("0"); assert(!log_csv_active && strstr(wire,"ERR")); tick+=25;
    }
    command("log clear"); assert(strstr(wire,"error") && flight_state==6 && stops==4); return 0;
  }
  export_csv(); fwrite(wire,1,used,stdout); return 0;
}
