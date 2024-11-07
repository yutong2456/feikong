#ifndef _ZPSOALGORITHM_H
#define _ZPSOALGORITHM_H
#include "main.h"
#include <stdlib.h>
#include <math.h>
#include "adrc.h"

#define RC_TIME 4000//摇杆回中多久后重新计算误差
#define SECONDS 10//定时器秒数（多少秒换一个粒子）
#define UPDATE_TIMES 2//粒子群更新次数
#define P_NUM 10//粒子群数量
#define P_DIMENSION 2//粒子维度
#define P_GLOBALGUIDECOE 2 //全局最优引导系数
#define P_LOCALGUIDECOE 2
#define P_MAXSPEED 2
#define CASE_X 0
#define CASE_Y 2
#define CASE_Z 4

extern float v_x_min[];
extern float v_x_max[];
extern float v_y_min[];
extern float v_y_max[];
extern float v_z_min[];
extern float v_z_max[];
extern int8_t Run_once_flag;
extern bool Cal_flag;


extern float stl_partical[P_NUM*P_DIMENSION*4];

//粒子群算法例子个体
class ZPSO_Partical
{
public:
    int _dimension; //粒子维度
    float* _position; //粒子所在位置数组指针
    float* _velocity; //粒子速度
    float* _bestPosition; //当前粒子搜索得到过的最优位置
    float _fitness; //粒子适应度
    float _bestFitness; //当前粒子搜索得到过的最优适应度
    //构造函数，粒子维度初始化为0
    ZPSO_Partical(void)
    {
        _dimension = 0;
    }
    //析构函数，释放粒子内存
    ~ZPSO_Partical(void)
    {
        if (_dimension)
        {
            delete[]_position;
            delete[]_velocity;
            delete[]_bestPosition;
        }
    }
		
void initial(int dimension);
void copy(ZPSO_Partical& partical);
};

//PSO算法
class ZPSO_Algorithm
{
public:
    int _dimension; //粒子群维度
    int _particalCount; //种群粒子数量
    float _globalGuideCoe; //全局最优引导系数
    float _localGuideCoe; //局部最优引导系数
    ZPSO_Partical _globalBestPartical; //搜索过程得到的全局最优粒子
    float* _positionMinValue; //粒子位置的最小界
    float* _positionMaxValue; //粒子位置的最大界
    float _maxSpeed; //粒子允许最大速度
    float _Fitness;
    int pso_Times;
    int pso_Cnt;
    float stl_p[P_NUM][P_DIMENSION];
    float stl_v[P_NUM][P_DIMENSION];
    ZPSO_Partical* _particalSet; //粒子集
    /***************************************************************
     * 函数名：ZPSO_Algorithm
     * 函数描述：构造一个PSO算法
     * 输入参数：
     *  objFunction：优化目标函数指针
     *  positionMinValue：解下界，其任一维度注意应低于上界
     *  positionMaxValue：解上界，其任一维度注意应高于下界
     *  dimension：解空间维度
     *  particalCount：种群粒子个数
     *  globalGuideCoe：粒子种群全局最优引导速度因子，默认为2
     *  localGuideCoe：粒子种群个体最优引导速度因子，默认为2
     *  maxSpeed：粒子运动最大速度
     * 输出参数：
     *  ZPSO_Algorithm&：构建得到的PSO算法本身
    ***************************************************************/
		ZPSO_Algorithm(){}
		
    ZPSO_Algorithm (float Fitness,
        float* positionMinValue, float* positionMaxValue,
        int dimension, int particalCount,
        float globalGuideCoe, float localGuideCoe,
					float maxSpeed):_Fitness(Fitness),_positionMinValue(positionMinValue),_positionMaxValue(positionMinValue),
						_dimension(dimension),_particalCount(particalCount),_globalGuideCoe(globalGuideCoe),_localGuideCoe(localGuideCoe),_maxSpeed(maxSpeed){}
							
							
		void PSO_SetParam(float* positionMinValue, float* positionMaxValue,int dimension, int particalCount,
        float globalGuideCoe, float localGuideCoe,float maxSpeed);
    /***************************************************************
     * 函数名：~ZPSO_Algorithm
     * 函数描述：析构一个PSO算法，释放算法内存
     * 输入参数：void
     * 输出参数：void
    ***************************************************************/
    ~ZPSO_Algorithm(void)
    {
        //释放内存
//        delete[]_positionMinValue;
//        delete[]_positionMaxValue;
//        delete[]_particalSet;
    }
    /***************************************************************
     * 函数名：rand0_1
     * 函数描述：生成一个0-1的均匀分布随机数
     * 输入参数：void
     * 输出参数：
     *  double：在0-1上均匀分布的随机数
    ***************************************************************/
    double rand0_1(void) { return((1.0 * rand()) / RAND_MAX); }

		void refresh();
  
		void randomlyInitial();
		
		void Not_randomlyInitial(uint8_t case_num);

		void update(uint8_t case_num);
		
		void assign_Fit(Fhan_Data*fhan_data);

};



extern ZPSO_Algorithm pso_position_x;
extern ZPSO_Algorithm pso_position_y;
extern ZPSO_Algorithm pso_position_z;


void Set_Best_Param(Fhan_Data*fhan_Input,ZPSO_Partical*pso_Input);
void adrc_pso_SetParam(Fhan_Data*fhan_Input,ZPSO_Algorithm*pso_Input);
#endif // _ZPSOALGORITHM_H

