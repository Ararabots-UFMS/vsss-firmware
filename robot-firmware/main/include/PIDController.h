#ifndef __PIDCONTROLLER_H__
#define __PIDCONTROLLER_H__

class PIDCONTROLLER
{
  protected:
    float error;
    float reading;
    float previousReading;
    float P;
    float I;
    float D;
    float goal;
    float lastTime;
    // FIX BUG 2: tamanho aumentado para 3 para acomodar o terminador '\0'
    char KP_Key[3] = "KP";
    char KI_Key[3] = "KI";
    char KD_Key[3] = "KD";

  public:
    float kP;
    float kI;
    float kD;

    // FIX BUG 2: ordem corrigida para (kP, kI, kD) — igual à implementação no .cpp
    PIDCONTROLLER(float _kP, float _kI, float _kD);
    PIDCONTROLLER();

    void  load_params();
    void  updateReading(float _reading);
    void  setGoal(float _goal = 0);
    float goal_();
    void  updateTime(unsigned long int t);
    void  set_PID(float kP, float kI, float kD);
    float control();
};

#endif