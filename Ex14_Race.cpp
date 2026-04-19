//公式 1CM = 800 Count
#include "arminno.h"
#include "innoRacer3.h"
innoRacer3 myRacer;

#define Debug 0
#define FREQ_CTRL               5   
#define CROSS_COUNT     1000 //設定交叉跑道判斷長度

#define Min_SPEED       1100    //記憶速度  
#define NORMAL_SPEED        1400    //循跡最低速
#define Max_SPEED           3000    //循跡最高速
#define StopDistance    50*800  //行進終點後50cm停車
#define STOP_SPEED 100          //行進終點後以速度單位100移動
#define IrThreshold2 40         //提示點與起始點的 Threshold 
#define IrThreshold5 50         //循跡感測器的 Threshold

//曲率加速減速度量，目前依照曲率分為13階，不同的曲率對應不同的加速減速力道。
#define Power_1   30
#define Power_2   10
#define Power_3   10
#define Power_4   10
#define Power_5   10
#define Power_6   10
#define Power_7    10
#define Power_8    10
#define Power_9    10
#define Power_10   10
#define Power_11   10
#define Power_12   10
#define Power_13   10

//曲率速度分配比例，將 ((Max_SPEED-NORMAL_SPEED)*LV_?/100)+NORMAL_SPEED 的方式計算每個曲率能分配到的最高速度為多少。
#define LV_1       50
#define LV_2       40
#define LV_3       30
#define LV_4       10
#define LV_5       9
#define LV_6       8
#define LV_7       7
#define LV_8       6
#define LV_9       5
#define LV_10      5
#define LV_11      3
#define LV_12      2
#define LV_13      1


//循跡PID
#define kP 9
#define kI 0
#define kD 300
//速度PID
#define ksP 50
#define ksI 3      
#define ksD 0


const short soffset = 0; //設定行進基準值
//定義輪動多少速度要執行加速減速
#define TACHInCnt 2400
int RecSpdOffset = 0;
int RaceSpdOffset = 0;

//------------------------------------------------------------------------
//  模組各別感測段落的誤差值 (0 ~ 127)
//------------------------------------------------------------------------
#define PID_SCALAR   2
const short sStrErr[]={250,500,750,1000,1250,1500,1750,2000}; 
//------------------------------------------------------------------------
//  直線加速各項設定值
//------------------------------------------------------------------------
unsigned char bStatus;
unsigned char bIR;
int len;

//------------------------------------------------------------------------
//  設定M1模組各項預設值
//------------------------------------------------------------------------
void Init(void)
{
    //設定PID參數
    myRacer.SetCtrlFreq(FREQ_CTRL);
    myRacer.SetP(kP);
    myRacer.SetI(kI);
    myRacer.SetD(kD);
    myRacer.SetScalar(PID_SCALAR);

    myRacer.SetOutsideMode(1);
    //設定各階感測誤差值
    myRacer.SetErrScale(sStrErr[0], sStrErr[1], sStrErr[2], sStrErr[3], sStrErr[4], sStrErr[5], sStrErr[6], sStrErr[7]);
  
    //設定速度相關資料
    myRacer.SetStraightSpd(NORMAL_SPEED);
  
    myRacer.SetCrossCount(CROSS_COUNT);
    myRacer.SetIrMode(1);
    
    myRacer.SetLineColor(0);
    myRacer.SetMotorDeadZone(soffset);  
    myRacer.SetIrThreshold(IrThreshold5,IrThreshold2);
    myRacer.SetPm(ksP);
    myRacer.SetIm(ksI);
    myRacer.SetDm(ksD);
    myRacer.SetScalarm(6);
    myRacer.SetSpeedCtrl(1);  
  
}
//------------------------------------------------------------------------
//  顯示跑道紀錄相關程序
//------------------------------------------------------------------------

void Stop()
{
  //終點停車副程序，同時判斷距離與速度，看哪個條件先達到即停止。
  myRacer.SetTachInLR(0,0);
  myRacer.SetStraightSpd(STOP_SPEED);
  int L,R,SPD;
  do{
    myRacer.GetCurSpeed(SPD);
    myRacer.TachInDual(L,R);
    if(SPD<=STOP_SPEED+10)
      myRacer.LongBeep();
  }while(((L+R)/2<StopDistance)&&(SPD>STOP_SPEED+500));
    myRacer.BrakeDual();    
  Pause(10000);
  myRacer.StopDual();
}
void REC_ROUTE(void) 
{
    myRacer.AutoBeep(2);    //設定經過曲率變化點發出提示
    
    //判斷跑道是否在中間
    do {
        myRacer.GetIr(bIR);
    } while((bIR & 0x08) == 0x00);
    myRacer.BuzzerOn();
    
    Pause(20000);
    myRacer.StartRec(2);    // 開啟記憶
    
    //判斷是否進入記憶狀態
    do {
        myRacer.GetRecStatus(bStatus);
    } while(bStatus != 1);
    
    //啟動PID速度控制
    myRacer.SetStraightSpd(Min_SPEED+RecSpdOffset);
    myRacer.SpdCtrlOn(0);

    //判斷是否偵測到開始點
    do {
            myRacer.GetRecStatus(bStatus);
    } while (bStatus != 2);
    
    //判斷是否偵測到結束點
    do {            
        myRacer.GetRecStatus(bStatus);  
    } while(bStatus != 0);
    
    //結束記憶
    Stop(); 
    myRacer.StopRec();
  
    
}


//------------------------------------------------------------------------
//  顯示競速直線加速相關程序
//------------------------------------------------------------------------

short SpdReg[3000];
unsigned char Dir[3000];
unsigned char cReg;
int iTotalCnt,iNxtCnt,iCheckCnt;
short sRecL,sRecR,sRecCur,sRecMark,sReg;
unsigned char Power[14] = {Power_1,Power_2,Power_3,Power_4,Power_5,Power_6,Power_7,Power_8,Power_9,Power_10,Power_11,Power_12,Power_13};
void SelectSpd()
{
  //取得總路段數
  len = myRacer.GetRecordSize();
  //依曲率計算每個路段的最高速度
  for(iNxtCnt = 0;iNxtCnt<len;iNxtCnt++)
  {
    //取得路段的參數
    myRacer.ReadRecord(iNxtCnt,sRecL,sRecR,sRecCur,sRecMark); 
    //判斷是否為直線
    if((sRecCur>-1100)&&(sRecCur<1100))
      {
        //若為直線，再判斷下一個路段是否為彎道
        myRacer.ReadRecord(iNxtCnt+1,sRecL,sRecR,sRecCur,sRecMark);   
        if((sRecCur<-1100)||(sRecCur>1100))
          SpdReg[iNxtCnt] = NORMAL_SPEED+RaceSpdOffset; //若為彎道分配為一般速度
        else
          SpdReg[iNxtCnt] = Max_SPEED;//若為直線分配為最高速度
        Dir[iNxtCnt]=2;
      }
    else 
      {
        //依曲率分配最高速度
        if((sRecCur>-1200)&&(sRecCur<1200))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_1)/100+NORMAL_SPEED+RaceSpdOffset;
        else if((sRecCur>-1300)&&(sRecCur<1300))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_2)/100+NORMAL_SPEED+RaceSpdOffset;
        else if((sRecCur>-1400)&&(sRecCur<1400))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_3)/100+NORMAL_SPEED+RaceSpdOffset;
        else if((sRecCur>-1500)&&(sRecCur<1500))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_4)/100+NORMAL_SPEED+RaceSpdOffset;        
        else if((sRecCur>-1600)&&(sRecCur<1600))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_5)/100+NORMAL_SPEED+RaceSpdOffset;        
        else if((sRecCur>-1700)&&(sRecCur<1700))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_6)/100+NORMAL_SPEED+RaceSpdOffset;        
        else if((sRecCur>-1800)&&(sRecCur<1800))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_7)/100+NORMAL_SPEED+RaceSpdOffset;        
        else if((sRecCur>-1900)&&(sRecCur<1900))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_8)/100+NORMAL_SPEED+RaceSpdOffset;     
        else if((sRecCur>-2000)&&(sRecCur<2000))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_9)/100+NORMAL_SPEED+RaceSpdOffset;       
        else if((sRecCur>-2100)&&(sRecCur<2100))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_10)/100+NORMAL_SPEED+RaceSpdOffset;    
        else if((sRecCur>-2200)&&(sRecCur<2200))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_11)/100+NORMAL_SPEED+RaceSpdOffset;    
        else if((sRecCur>-2300)&&(sRecCur<2300))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_12)/100+NORMAL_SPEED+RaceSpdOffset;    
        else if((sRecCur>-2400)&&(sRecCur<2400))
          SpdReg[iNxtCnt]=((Max_SPEED-NORMAL_SPEED)*LV_13)/100+NORMAL_SPEED+RaceSpdOffset;            
        else
          SpdReg[iNxtCnt]=NORMAL_SPEED+RaceSpdOffset;             
        
        if(sRecCur<0)
          Dir[iNxtCnt]=0;
        else
          Dir[iNxtCnt]=1;
        //判斷下一個路段是否為相反的彎道        
        myRacer.ReadRecord(iNxtCnt+1,sRecL,sRecR,sReg,sRecMark);          
        if(((sRecCur>0)&&(sReg<0))||((sRecCur<0)&&(sReg>0)))
          SpdReg[iNxtCnt]=NORMAL_SPEED+RaceSpdOffset;                  
      }
      #if((Debug==1)||(Debug==3))
        printf("%d   %d   %d   %d    %d\n\r",iNxtCnt,sRecCur,sRecMark,SpdReg[iNxtCnt],Dir[iNxtCnt]);
      #endif
  }
  //設定最後終點的速度
  SpdReg[0] = NORMAL_SPEED+RaceSpdOffset;
  SpdReg[iNxtCnt-1] = NORMAL_SPEED + Power[0]*4+RaceSpdOffset;
  #if(Debug)
    printf("%d       %d      %d\n\r",SpdReg[0],SpdReg[iNxtCnt-1],iCheckCnt);
  #endif
  
  
  for(iNxtCnt = 0;iNxtCnt<len-4;iNxtCnt++)
  {
    //取得路段的參數
    myRacer.ReadRecord(iNxtCnt,sRecL,sRecR,sRecCur,sRecMark);   
    if(sRecMark)
    {
      SpdReg[iNxtCnt-1]=SpdReg[iNxtCnt+2];
      SpdReg[iNxtCnt]=SpdReg[iNxtCnt+2];
      SpdReg[iNxtCnt+1]=SpdReg[iNxtCnt+2];
    }
     #if((Debug==1)||(Debug==3))
        printf("%d   %d\n\r",iNxtCnt-1,SpdReg[iNxtCnt-1]);
      #endif
  }
  
  
  //依照加速力道回推每個區段的速度
  short sCurReg;
  for(iNxtCnt = len-2;iNxtCnt>0;iNxtCnt--)
    {
      //若距離小於單位
      myRacer.ReadRecord(iNxtCnt,sRecL,sRecR,sCurReg,sRecMark); //取得當前路段資訊
      if(((sRecL+sRecR)/2)<=((3*800)/2))
        SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1];
      else
      {
        myRacer.ReadRecord(iNxtCnt+1,sRecL,sRecR,sReg,sRecMark); //取得下一個路段資訊      
        //若當前與下一個路段皆為直線，加速。
        if(Dir[iNxtCnt+1]==2)
        {
          //若加速後的速度，有超過上限，則以上限為主。
          if((SpdReg[iNxtCnt+1]+Power[0])<SpdReg[iNxtCnt])
            SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[0];
        }
        else if(Dir[iNxtCnt+1]!=(Dir[iNxtCnt])) //若下一個路段與當前路段不同，減速。
          SpdReg[iNxtCnt]= NORMAL_SPEED+RaceSpdOffset-100;            
      else //為同一方向的彎 加速
        {
          if((sRecCur>-1200)&&(sRecCur<1200))
            {
              if((SpdReg[iNxtCnt+1]+Power[1])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[1];             
            }  
          else if((sRecCur>-1300)&&(sRecCur<1300))
            {
              if((SpdReg[iNxtCnt+1]+Power[2])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[2];             
            } 
          else if((sRecCur>-1400)&&(sRecCur<1400))
            {
              if((SpdReg[iNxtCnt+1]+Power[3])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[3];             
            } 
          else if((sRecCur>-1500)&&(sRecCur<1500))
            {
              if((SpdReg[iNxtCnt+1]+Power[4])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[4];             
            }       
          else if((sRecCur>-1600)&&(sRecCur<1600))
            {
              if((SpdReg[iNxtCnt+1]+Power[5])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[5];             
            }       
          else if((sRecCur>-1700)&&(sRecCur<1700))
            {
              if((SpdReg[iNxtCnt+1]+Power[6])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[6];             
            }       
          else if((sRecCur>-1800)&&(sRecCur<1800))
            {
              if((SpdReg[iNxtCnt+1]+Power[7])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[7];             
            }        
          else if((sRecCur>-1900)&&(sRecCur<1900))
            {
              if((SpdReg[iNxtCnt+1]+Power[8])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[8];             
            }  
          else if((sRecCur>-2000)&&(sRecCur<2000))
            {
              if((SpdReg[iNxtCnt+1]+Power[9])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[9];             
            }  
          else if((sRecCur>-2100)&&(sRecCur<2100))
            {
              if((SpdReg[iNxtCnt+1]+Power[10])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[10];             
            }  
          else if((sRecCur>-2200)&&(sRecCur<2200))
            {
              if((SpdReg[iNxtCnt+1]+Power[11])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[11];             
            }  
          else if((sRecCur>-2300)&&(sRecCur<2300))
            {
              if((SpdReg[iNxtCnt+1]+Power[12])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[12];             
            }  
          else if((sRecCur>-2400)&&(sRecCur<2400))
            {
              if((SpdReg[iNxtCnt+1]+Power[13])<SpdReg[iNxtCnt])
                SpdReg[iNxtCnt] = SpdReg[iNxtCnt+1]+Power[13];             
            }  
            
          else
            SpdReg[iNxtCnt]=SpdReg[iNxtCnt+1];  
            }
          }            
        if(SpdReg[iNxtCnt]>Max_SPEED)
          SpdReg[iNxtCnt]=Max_SPEED;
        else if (SpdReg[iNxtCnt]<NORMAL_SPEED)
          SpdReg[iNxtCnt]=NORMAL_SPEED;
        #if((Debug==2)||(Debug==3))
        printf("%d   %d    %d\n\r",iNxtCnt,SpdReg[iNxtCnt],sRecMark);
        #endif
      } 
 }
     

void RACE_ROUTE(void) 
{
    int dwCnt;
    
    SelectSpd();
    
  
        //判斷是否於中間位置
        do {
            myRacer.GetIr(bIR);
        } while((bIR & 0x08) == 0x00);
        myRacer.BuzzerOn(); 
        Pause(20000);
        
    myRacer.AutoBeep(2);
        
        myRacer.StartRec(3);
        //判斷是否進入記憶模式
        do {
            myRacer.GetRecStatus(bStatus);
        } while(bStatus != 1);
    
        myRacer.SetStraightSpd(NORMAL_SPEED);
        myRacer.SpdCtrlOn(0);
        //判斷是否經過開始點
        do {
            myRacer.GetRecStatus(bStatus);
        } while(bStatus != 2);  
    
    
    // 取得各路段資訊，判斷是否做直線加速
    int i,len = myRacer.GetRecordSize();        
    int16_t R;

  unsigned char AccFlag = 0;
  int dwCntPrev = -1;
  do {          
        myRacer.GetSecCnt(dwCnt);           
    if(dwCntPrev != dwCnt) {
      dwCntPrev = dwCnt;
       myRacer.SetStraightSpd(SpdReg[dwCnt]);
      //CheckSpd(SpdReg[dwCnt]);
    }
        myRacer.GetRecStatus(bStatus);
    } while(bStatus != 0);
    Stop(); 
    myRacer.StopRec();
}

void ChangeSpd()
{
  int iSpdL,iSpdR;
  myRacer.TachInDual(iSpdL,iSpdR);

  if(iSpdL>=TACHInCnt)
  {
    RaceSpdOffset = RaceSpdOffset + 50;
    myRacer.Led1On();
    myRacer.Beep();
    Pause(10000);
    myRacer.Led1Off();
    Pause(10000);
    myRacer.SetTachInLR(0,0);
//    printf("%d     %d\r\n",RaceSpdOffset,RecSpdOffset);
  }else if(iSpdL <=-TACHInCnt)
  {
    RaceSpdOffset = RaceSpdOffset - 50;
    myRacer.Led1On();
    myRacer.Beep();
    Pause(10000);
    myRacer.Led1Off(); 
    Pause(10000);
    myRacer.SetTachInLR(0,0);    
//    printf("%d     %d\r\n",RaceSpdOffset,RecSpdOffset);
  }
  if(iSpdR>=TACHInCnt)
  {
    RecSpdOffset = RecSpdOffset + 50;
    myRacer.Led0On();
    myRacer.Beep();
    Pause(10000);
    myRacer.Led0Off();
    Pause(10000);
    myRacer.SetTachInLR(0,0);
//    printf("%d     %d\r\n",RaceSpdOffset,RecSpdOffset);
  }else if(iSpdR <=-TACHInCnt)
  {
    RecSpdOffset = RecSpdOffset - 50;
    myRacer.Led0On();
    myRacer.Beep();
    Pause(10000);
    myRacer.Led0Off();  
    Pause(10000);
    myRacer.SetTachInLR(0,0);
//    printf("%d     %d\r\n",RaceSpdOffset,RecSpdOffset);
    
  }  
  
}
int main(void)
{

    for(int i = 0 ; i < 2 ;i++) {
        myRacer.LedOn();
        Pause(2000);
        myRacer.LedOff();   
        Pause(2000);
    } 
    
    Init();
    
#if((Debug==1)||(Debug==2)||(Debug==3))
  SelectSpd();
#elif(Debug==4)
    int len = myRacer.GetRecordSize();  
    printf("%d\r\n", len);
    int16_t L, R, G, A;
    for(int i = 0 ; i < len ; i++) {
        myRacer.ReadRecord(i, L, R, G, A);
        printf("%d %d %d %d %d\r\n", i, L, R, G, A);
    }           
#endif
  unsigned short CheckButtonPress = 0;
    while(1) {
  
        //判斷按鈕是否被按下
        if(myRacer.GetButton0State() == 0) {
      CheckButtonPress = 0;
        do{
            if(myRacer.GetButton0State()==1)
      {
        myRacer.Led0On();                   
        REC_ROUTE();        
        myRacer.LedOff();           
                break;
      }  
        }while(CheckButtonPress++<8000);
    
    if(CheckButtonPress >= 8000)
    {
      myRacer.Beep();
      for(int i = 0 ; i < 5 ;i++) {
        myRacer.LedOn();
        Pause(2000);
        myRacer.LedOff();   
        Pause(2000);
      }         
      myRacer.SetTachInLR(0,0);      
      do{
        ChangeSpd();
      }while(myRacer.GetButton0State()==1);
      myRacer.Beep();
      for(int i = 0 ; i < 5 ;i++) {
        myRacer.LedOn();
        Pause(2000);
        myRacer.LedOff();   
        Pause(2000);
      }            
    }
   
        }           
        else if(myRacer.GetButton1State() == 0) {           
            myRacer.Led1On();                               
            RACE_ROUTE();       
            myRacer.LedOff();               
        }           
    }       
}
