//###########################################################################
//鍗曠浉鐢靛帇鐩镐綅妫�娴嬬▼搴�
//  -鍩轰簬F28379D LaunchPad鏋勫缓浜嗗崟鐩窹LL鐨勫熀鏈帶鍒朵唬鐮�
//###########################################################################
//********************PocketBench鍔熺巼鍙樻崲鍣ㄦ帶鍒朵唬鐮佽鍙瘉**************************
//鐢ㄦ埛浣跨敤鏈蒋浠朵腑鐨勬簮绋嬪簭鏃跺繀椤婚伒寰狦NU GENERAL PUBLIC LICENSE 3.0 (GPL 3.0)寮�婧愯蒋浠惰鍙瘉锛�
//璇ュ崗璁彲浠ュ湪浠ヤ笅缃戠珯涓煡鐪媓ttps://www.gnu.org/licenses/gpl-3.0.en.html
//鍚屾椂杩樺繀椤婚伒瀹堜互涓嬮澶栫殑璁稿彲璇佽姹傘��
//1銆佽婧愮▼搴忎粎闄愪簬鍜孭ocketBench瀹炴椂浠跨湡鍣ㄩ厤濂椾娇鐢紝涓嶅緱鐢ㄤ簬鍏朵粬鐢ㄩ�斻��
//2銆佸鏋滄湁鍏朵粬鐢ㄩ�旈渶姹傦紝蹇呴』浜嬪厛鍙栧緱PocketBench寮�鍙戣�呮矆纾婄殑鍚屾剰
//
//***************************************************************************
//
//###########################################################################
// $TI Release: F2837xD Support Library v3.09.00.00 $
// $Release Date: Thu Mar 19 07:35:24 IST 2020 $
// $Copyright:
// Copyright (C) 2013-2020 Texas Instruments Incorporated - http://www.ti.com/
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//   Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
//
//   Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the
//   distribution.
//
//   Neither the name of Texas Instruments Incorporated nor the names of
//   its contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
// $
//###########################################################################
// Included Files
//
#include "F28x_Project.h"
#include "math.h"
#include "stdlib.h"
//
// Defines

#define SINGLE

//寮�鍏抽鐜�
#define FSPWM 10000
//CPU鏃堕挓棰戠巼
#define SYSCLK 200000000

//鏁板甯告暟瀹氫箟
#define PI2_3 2.0943951023931954923084289221863
#define PI4_3 4.1887902047863909846168578443727
#define SQRT3 1.7320508075688772935274463415059
#define PI2   6.283185307179586476925286766559
#define SQRT3_2 0.86602540378443864676372317075294鈥�
#define PI 3.1415926535897932384626433832795


//ADC鍙傝�冪數鍘�
#define ADCREF 3.0
//12浣岮DC鑼冨洿
#define ADCSCALE 4096
//鐢垫祦浼犳劅鍣� 杞崲姣� 闇�鍜孭ocketBench浼犳劅鍣ㄥ弬鏁颁竴鑷�
#define CURRENT_SENSOR_RATIO 0.2
//鐢靛帇浼犳劅鍣� 杞崲姣� 闇�鍜孭ocketBench浼犳劅鍣ㄥ弬鏁颁竴鑷�
#define VOLTAGE_SENSOR_RATIO 0.002

#define IAC_CAL 1.65

#define MAXRECORDN 400
//Variables

/***************鍗曠浉骞剁綉閫嗗彉鍣ㄥ弬鏁�******************/
float Lph;      //鐩哥數鎰�
float Rph;      //鐩哥數闃�
float Vdc;      //鐩存祦姣嶇嚎鐢靛帇
float PLL_Damping; // PLL阻尼系数
float PLL_wn;      // PLL自然频率

// 定义上次电角度变量
float LastElecttheta;
/****************閿佺浉鐜弬鏁�***********************/
float PLLkza;   //婊ゆ尝鍣ㄨ绠楃郴鏁発za
float PLLkzb;   //婊ゆ尝鍣ㄨ绠楃郴鏁発zb
float PLLkp;    //婊ゆ尝鍣ㄦ瘮渚嬬幆鑺傜郴鏁�
float PLLTi;    //鏃堕棿甯告暟
float ErrorPD;           //閴寸浉鍣ㄨ緭鍑轰俊鍙�
float LastErrorPD;       //鍓嶄竴姝ラ壌鐩稿櫒杈撳嚭淇″彿
float ve;                //浼拌鐢靛帇淇″彿
float VLowpass;          //婊ゆ尝鍣ㄨ緭鍑�
float wg;                //浼扮畻瑙掗�熷害
float ElecTheta=0;       //褰撳墠浜ゆ祦婧愯搴﹁緭鍑�
float LastElectheta;     //鍓嶄竴姝ヤ氦娴佹簮瑙掑害杈撳嚭
float LastVLowpass;      //鍓嶄竴姝ヤ綆閫氭护娉㈠櫒杈撳嚭
float PLLDamping;        //婊ゆ尝鍣ㄩ樆灏�
float PLLwn;             //婊ゆ尝鍣ㄥ甫瀹�
float Vg;                //鐢电綉鐢靛帇
float wc;                //鐢电綉棰戠巼
float ACVoltageEstimate; //鐢盤LL閲嶅缓鐨勭浉鐢靛帇

float EabProbe[MAXRECORDN];
float EabReconProbe[MAXRECORDN];
unsigned int i=0;
/****************ADC鍙傛暟***********************/
int EacADC;            //ADC浜ゆ祦婧愮數鍘嬪師濮嬫暟鎹�
int NoiseLevel;        //娴嬭瘯閿佺浉鐜椂娉ㄥ叆鍣煶姘村钩
float Iarm;             //浜ゆ祦鐢垫祦
float Eac;             //浜ゆ祦婧愮數鍘�
int EacOffset;         //浜ゆ祦婧愮數鍘嬪亸缃�
int IacOffset;         //浜ゆ祦鐢垫祦鍋忕疆
float CoeffEac;        //浠嶢DC鍘熷鏁版嵁鍒板疄闄呬氦娴佹簮鐢靛帇鐨勮浆鎹㈢郴鏁�
float CoeffIac;        //浠嶢DC鍘熷鏁版嵁鍒板疄闄呬氦娴佺數娴佺殑杞崲绯绘暟

/****************鎺у埗鍣ㄥ弬鏁�**********************/
float Iackp;                //鐢垫祦鐜帶鍒跺櫒姣斾緥绯绘暟
float Iacki;                //鐢垫祦鐜帶鍒跺櫒绉垎绯绘暟
float Iackza;               //鐢垫祦鐜帶鍒跺櫒璁＄畻绯绘暟kza
float Iackzb;               //鐢垫祦鐜帶鍒跺櫒璁＄畻绯绘暟kzb
float Iacwcr;               //鐢垫祦鐜┛瓒婇鐜�
float RefIp;                //鍙傝�冪數娴佸嘲鍊�
float RefIarm;               //鍙傝�冪數娴佺灛鏃跺��
float Phi;                  //鍙傝�冪數娴佺浉瑙�
float IarmError;             //鐢垫祦鐜宸�
float LastIarmError;         //涓婁竴姝ョ數娴佺幆璇樊

float Varm;                  //鍗曠浉閫嗗彉鍣ㄨ緭鍑虹數鍘�
float VL;                   //鐢垫劅鐢靛帇
float LastVL;               //涓婁竴姝ョ數鎰熺數鍘�
float Tsi;                  //绂绘暎鍛ㄦ湡

/****************PWM璋冨埗鍙傛暟**********************/
float Ta;               //A鐩镐笂妗ヨ噦鍗犵┖姣�
float Tb;               //B鐩镐笂妗ヨ噦鍗犵┖姣�
int TBPRD;              //PWM鍛ㄦ湡瀵勫瓨鍣ㄨ缃��
int HalfTBPRD;          //鍗婁釜PWM鍛ㄦ湡瀵瑰簲璁℃暟鍊�
int ShutDownPWM=1;      //璁句负1鍏抽棴鎺у埗鍣紝鎵�鏈塒WM杈撳嚭缃负浣庣數骞筹紝璁句负0鍚姩鎺у埗鍣�
// 定义离散化传递函数的系数
// 定义离散化传递函数的系数
float compensator_num[3] = {0, 0.7924, -0.4827, -0.0734};
float compensator_den[3] = {1, -1.0864, 0.0883, -0.0019};

// 定义SOGI-PLL状态变量
float x1 = 0.0, x2 = 0.0, x3 = 0.0, x4 = 0.0;
float omega_est = 0.0;   // 估计的角频率
float theta_est = 0.0;   // 估计的角度

// Functions
//閰嶇疆ADC杞崲鍣�
void ConfigureADC(void);
//閰嶇疆EPWM妯″潡
void InitEPWM(void);
//ADC涓柇杩涚▼
interrupt void adca_isr(void);
//鐢垫祦鐜帶鍒跺嚱鏁�
void CurrentPIControl(void);

// Main
void main(void)
{

    //鍗曠浉骞剁綉閫嗗彉鍣ㄥ弬鏁�
    //闇�鍜孭ocketBench涓彉鎹㈠櫒鍙傛暟涓�鑷�
    Lph=0.005;
    Rph=0.5;
    Vdc=400;
    Vg=1100*sqrt(2);
    wc=PI2*60;





    Iacwcr=PI2*5000;
    Iackp=Iacwcr*Lph;
    Iacki=Iacwcr*Rph;

    RefIarm=0;



    Tsi=1.0/FSPWM;

    Iackza=Iackp+Iacki*Tsi;
    Iackzb=-Iackp;


    // 定义离散化传递函数的系数
    float compensator_num[3] = {0, 0.7924, -0.4827, -0.0734};
    float compensator_den[3] = {1, -1.0864, 0.0883, -0.0019};

    // 定义SOGI-PLL状态变量
    float x1 = 0.0, x2 = 0.0, x3 = 0.0, x4 = 0.0;
    float omega_est = 0.0;   // 估计的角频率
    float theta_est = 0.0;   // 估计的角度
    // PLL参数初始化
    float PLL_Damping = 0.707;  // PLL阻尼系数
    float PLL_wn = 20 * M_PI;   // PLL自然频率
    float PLLkp = sqrt(2) * PLL_Damping * PLL_wn / Vg;
    float PLLTi = sqrt(2) * PLL_Damping / PLL_wn;


    PLLkza=PLLkp+PLLkp*Tsi/PLLTi;
    PLLkzb=-PLLkp;

    // 鍒濆鍖栨椂閽�
    InitSysCtrl();

    // 鍒濆鍖朠WM绔彛GPIO璁剧疆
    InitGpio();
    InitEPwm2Gpio();
    InitEPwm3Gpio();

    // 绂佺敤鎵�鏈塁PU涓柇
    DINT;

    // 鍒濆鍖栧璁句腑鏂紝娓呴櫎鎵�鏈夊璁句腑鏂爣蹇椾綅
    InitPieCtrl();

    // 娓呴櫎鎵�鏈夊璁句腑鏂爣蹇椾綅
    IER = 0x0000;
    IFR = 0x0000;

    // 鍒濆鍖栦腑鏂悜閲忚〃
    InitPieVectTable();

    EALLOW; // This is needed to write to EALLOW protected registers
    //閰嶇疆ADCA涓柇鍚戦噺锛屽皢鍏舵寚鍚慳dca_isr鍑芥暟
    PieVectTable.ADCA1_INT = &adca_isr;
    EDIS;   // This is needed to disable write to EALLOW protected registers

    //閰嶇疆ADC
    ConfigureADC();
    //鍒濆鍖朠WM
    InitEPWM();


    // 閰嶇疆DAC锛岀敤浜巇ebug
    EALLOW;
    //DAC_A 杈撳嚭涓� A0寮曡剼
    CpuSysRegs.PCLKCR16.bit.DAC_A=1;
    DacaRegs.DACCTL.bit.DACREFSEL = 1;   //VREFHIA 浣滀负鍙傝�� 3.0V
    DacaRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacaRegs.DACVALS.all = 0;

    //DAC_B 杈撳嚭涓篈1寮曡剼
    CpuSysRegs.PCLKCR16.bit.DAC_B=1;
    DacbRegs.DACCTL.bit.DACREFSEL = 1;   //VREFHIB 浣滀负鍙傝�� 3.0V
    DacbRegs.DACOUTEN.bit.DACOUTEN = 1;
    DacbRegs.DACVALS.all = 0;
    DELAY_US(1000);
    EDIS;

    //浣胯兘CPU 1鍙蜂腑鏂粍锛�1鍙蜂腑鏂粍瀵瑰簲ADC涓柇
    IER |= M_INT1;

    // 浣胯兘鍏ㄥ眬涓柇
    EINT;
    ERTM;

    // 浣胯兘ADC澶栬涓柇
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;

    // 鑳屾櫙寰幆
    while(1)
    {
        asm ("    NOP");
    }
}

//鍒濆鍖朎PWM2鍜孍PWM3
void InitEPWM()
{
    EALLOW;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0;

    ClkCfgRegs.PERCLKDIVSEL.bit.EPWMCLKDIV=0;  //璁剧疆 EPWMCLK=SYSCLK=200MHz 鍙傝�� REF 3.15.10.14
    TBPRD=SYSCLK/2/FSPWM;           //璁＄畻鍛ㄦ湡瀵勫瓨鍣ㄥ��
    HalfTBPRD=SYSCLK/4/FSPWM;
    /*************************PWM 2 setup***************************/
    EPwm2Regs.TBPRD = TBPRD;          // 璁剧疆PWM鍛ㄦ湡
    EPwm2Regs.TBCTR = 0x0000;         // 娓呴櫎PWM璁℃暟鍣�

    EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;  // 璁剧疆鍚戜笂鍚戜笅璁℃暟妯″紡
    EPwm2Regs.TBCTL.bit.SYNCOSEL= 0;                //Output sync signal EPWMSYNCI
    //璁剧疆PWM鏃堕挓鍒嗛
    EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;

    // 閰嶇疆褰卞瓙瀵勫瓨鍣�
    EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;  // 浣胯兘PWM姣旇緝鍊煎瘎瀛樺櫒鐨勫奖瀛愬瘎瀛樺櫒
    EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_PRD; // 褰撹鏁板�肩瓑浜庡懆鏈熷�兼椂灏嗗奖瀛愬瘎瀛樺櫒杞藉叆瀹為檯瀵勫瓨鍣�

    // 璁剧疆姣旇緝琛屼负
    EPwm2Regs.AQCTLA.bit.CAU = AQ_CLEAR;            // 鍚戜笂璁℃暟鍜屾瘮杈冨�煎尮閰嶆椂   EPWM2A杈撳嚭涓轰綆鐢靛钩
    EPwm2Regs.AQCTLA.bit.CAD = AQ_SET;              // 鍚戜笅璁℃暟鍜屾瘮杈冨�煎尮閰嶆椂   EPWM2A杈撳嚭涓洪珮鐢靛钩
    EPwm2Regs.AQCTLB.bit.CAU = AQ_SET;              // 鍚戜笂璁℃暟鍜屾瘮杈冨�煎尮閰嶆椂   EPWM2B杈撳嚭涓轰綆鐢靛钩
    EPwm2Regs.AQCTLB.bit.CAD = AQ_CLEAR;            // 鍚戜笅璁℃暟鍜屾瘮杈冨�煎尮閰嶆椂   EPWM2B杈撳嚭涓洪珮鐢靛钩

    //閰嶇疆淇濇姢
    EPwm2Regs.TZCTL.bit.TZA=2;    //淇濇姢鐘舵�佹椂PWM2A杈撳嚭涓轰綆鐢靛钩
    EPwm2Regs.TZCTL.bit.TZB=2;    //淇濇姢鐘舵�佹椂PWM2B杈撳嚭涓轰綆鐢靛钩

    /*************************PWM 3 setup***************************/
    //PWM 3璁剧疆鍜孭WM 2璁剧疆鐩稿悓
    EPwm3Regs.TBPRD = TBPRD;          // Set timer period
    EPwm3Regs.TBCTR = 0x0000;                  // Clear counter
    // Setup counter mode
    //
    //PWM clock is SYSCLK/2/HSPCLKDIV/CLKDIV, the PWM clock is SYSCLK/2 here
    EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Count up and down
    EPwm3Regs.TBCTL.bit.SYNCOSEL= 0;     //Output sync signal EPWMSYNCI
    EPwm3Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;       // Clock ratio to SYSCLKOUT
    EPwm3Regs.TBCTL.bit.CLKDIV = TB_DIV1;

    // Setup shadowing
    EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
    EPwm3Regs.CMPCTL.bit.LOADAMODE = CC_CTR_PRD; // Load on TBPRD

    // Set actions
    // Complimentary output for PWM channel A and B
    // dead band is inserted by config CMPA and CMPB register
    EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR;            // clear PWM3A on event A, up count
    EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;              // set PWM3A on event A, down count
    EPwm3Regs.AQCTLB.bit.CAU = AQ_SET;              // set PWM3B on event B, up count
    EPwm3Regs.AQCTLB.bit.CAD = AQ_CLEAR;            // clear PWM3B on event B, down count

    //Trip setup
    EPwm3Regs.TZCTL.bit.TZA=2;    //force EPWMA to low state when tripped
    EPwm3Regs.TZCTL.bit.TZB=2;    //force EPWMB to low state when tripped


    /*************************PWM2 SOC 閰嶇疆***************************/
    EPwm2Regs.ETSEL.bit.SOCAEN    = 1;    // 浣胯兘A缁凷OC淇″彿
    EPwm2Regs.ETSEL.bit.SOCASEL    = 1;   // PWM璁℃暟鍣ㄤ负0鏃惰Е鍙慡OC
    EPwm2Regs.ETPS.bit.SOCAPRD = 1;       // 鍦ㄧ涓�娆℃弧瓒虫潯浠舵椂灏变骇鐢烻OC淇″彿

    //浣胯兘PWM鏃堕挓
    CpuSysRegs.PCLKCR2.bit.EPWM1=1;
    CpuSysRegs.PCLKCR2.bit.EPWM2=1;
    CpuSysRegs.PCLKCR2.bit.EPWM3=1;
    CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 1;

    EDIS;
}

//閰嶇疆ADC妯″潡
void ConfigureADC(void)
{
    //ADC妯″潡寮曡剼锛孡aunchPad杞帴鏉垮紩鑴氫笌淇″彿鐨勫叧绯�
    //C2-->DAC_A-->浜ゆ祦鐢垫祦
    //A3-->DAC_B-->浜ゆ祦婧愮數鍘�
    //ADC鍙傛暟
    //璁剧疆浜ゆ祦鐢靛帇鍋忕疆锛屽搴斾紶鎰熷櫒鍋忕疆1.5V
    EacOffset=2048;
    //浜ゆ祦鐢靛帇杞崲绯绘暟
    CoeffEac=ADCREF/ADCSCALE/VOLTAGE_SENSOR_RATIO;
    //璁剧疆浜ゆ祦鐢垫祦鍋忕疆锛屽搴斾紶鎰熷櫒鍋忕疆1.5V
    IacOffset=2048;
    //浜ゆ祦鐢垫祦杞崲鍣ㄧ郴鏁�
    CoeffIac=ADCREF/ADCSCALE/CURRENT_SENSOR_RATIO;

    EALLOW;
    //浣胯兘ADC鏃堕挓
    CpuSysRegs.PCLKCR13.bit.ADC_A=1;
    CpuSysRegs.PCLKCR13.bit.ADC_C=1;

    //鍦�28379d LaunchPad涓夾DC鍙傝�冪數鍘嬫槸3V
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6;      //閰嶇疆ADC A妯″潡鏃堕挓鍒嗛  /4
    //灏咥DC A妯″潡璁剧疆鎴�12浣嶏紝鍗曠妯″紡
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);

    AdccRegs.ADCCTL2.bit.PRESCALE = 6;      //閰嶇疆ADC C妯″潡鏃堕挓鍒嗛  /4
    //灏咥DC C妯″潡璁剧疆鎴�12浣嶏紝鍗曠妯″紡
    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE);

    //鍚姩ADC
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    //寤惰繜1ms鐢ㄤ簬鍚姩ADC
    DELAY_US(1000);

    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 3;  //SOC0杞崲A3寮曡剼, 浜ゆ祦鐢靛帇婧�
    AdcaRegs.ADCSOC0CTL.bit.ACQPS =20; //閲囨牱绐楀彛璁剧疆涓�100 SYSCLK 鍛ㄦ湡
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 7; //鐢眅PWM2 SOCA瑙﹀彂

    AdccRegs.ADCSOC0CTL.bit.CHSEL = 2;  //SOC0杞崲C2寮曡剼, 浜ゆ祦鐢垫祦
    AdccRegs.ADCSOC0CTL.bit.ACQPS = 20; //閲囨牱绐楀彛璁剧疆涓�100 SYSCLK 鍛ㄦ湡
    AdccRegs.ADCSOC0CTL.bit.TRIGSEL = 7; //鐢眅PWM2 SOCA瑙﹀彂

    //Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //ADC-A SOC0 缁撴潫鍚庤Е鍙慉DC涓柇
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1;   //浣胯兘ADC涓柇
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //娓呴櫎ADC涓柇鏍囧織浣�
    EDIS;
}
#define Ts    1.0 / 10000      // 采样时间 (10kHz)
float time = 0.0;  // 时间计数器
// ADC涓柇杩涚▼
interrupt void adca_isr(void)
{
    // 估计电压信号
    ve = cos(ElecTheta);  // 根据当前估计的角度计算参考电压信号

    // 读取Eac
    // EacADC = (int)AdcaResultRegs.ADCRESULT0;  // 直接读取ADC结果（未加噪声）

    // 在ADC原始读入数据中添加噪音（用于模拟实际电网中的噪声）
    EacADC = (int)AdcaResultRegs.ADCRESULT0 + (rand() % NoiseLevel - NoiseLevel / 2);
    Eac = (EacADC - EacOffset) * CoeffEac;  // 将ADC值转换为实际的电压值

    // 鉴相器计算
    ErrorPD = Eac * ve;  // 计算输入电压与参考信号的相位误差

// 应用离散补偿器
float compensator_num[3] = {0, 0.0312, -0.0306};
float compensator_den[3] = {1, -2, 1};

    float filtered_error = 0;
    filtered_error = compensator_num[1] * ErrorPD + compensator_num[2] * LastErrorPD
                     - compensator_den[1] * filtered_error - compensator_den[2] * LastErrorPD;
    // 使用离散传递函数的系数更新误差信号，以实现滤波和相位补偿

    // 低通滤波器计算
    VLowpass = LastVLowpass + PLLkza * ErrorPD + PLLkzb * LastErrorPD;
    // 利用离散化的PI控制器系数更新低通滤波器的输出
    LastVLowpass = VLowpass;  // 更新低通滤波器的输出用于下次迭代
    LastErrorPD = ErrorPD;    // 更新误差用于下次迭代

    // 加wc频率前馈
    wg = VLowpass + wc;  // 将低通滤波后的误差与基础角频率相加，得到估计的角频率
}


void CurrentPIControl(void)
{
    //鏍规嵁鍙傝�冪數娴佸嘲鍊糝efIp鐢熸垚鍙傝�冧氦娴佺數娴佷俊鍙�
    RefIarm=RefIp*sin(ElecTheta+Phi);
    //鐢垫祦PI鎺у埗鍣ㄨ绠�
    IarmError=RefIarm-Iarm;
    VL=LastVL+Iackza*IarmError+Iackzb*LastIarmError;
    LastVL=VL;
    LastIarmError=IarmError;
    //灏嗕氦娴佹簮鐢靛帇Eac鍓嶉
    Varm=VL+Eac;
    //闄愬埗Vac杈撳嚭鑼冨洿
    if (Varm>Vdc)
    {
        Varm=Vdc;
    }
    else if(Varm<-Vdc)
    {
        Varm=-Vdc;
    }
    //璁＄畻涓や釜妗ヨ噦涓笂妗ヨ噦鐨勫崰绌烘瘮
    Ta=(Varm+Vdc)*0.5/Vdc;
    Tb=(-Varm+Vdc)*0.5/Vdc;
    //鏀瑰啓PWM姣旇緝鍊煎瘎瀛樺櫒
    EPwm2Regs.CMPA.bit.CMPA = Ta*HalfTBPRD;
    EPwm3Regs.CMPA.bit.CMPA = Tb*HalfTBPRD;
}

// End of file





