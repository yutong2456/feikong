#include "ZPSOAlgorithm.h"
#include "flash_test.h"

//#include "iostream.h"
using namespace std;
/*b0  w  beta_1 bata_2*/
float v_x_min[3] = { 10,0.8,0 };
float v_x_max[3] = { 50,2,0.5 };
float v_y_min[3] = { 10,0.8,0 };
float v_y_max[3] = { 50,2,0.5 };
// float v_z_min[3] = { 10,0.8,0 };
// float v_z_max[3] = { 50,0.1,0.1 };
int8_t Run_once_flag=0;
bool Cal_flag=true;



float stl_partical[P_NUM*P_DIMENSION*4];


//ZPSO_Algorithm pso_position_x;
//ZPSO_Algorithm pso_position_y;
// ZPSO_Algorithm pso_position_z;


	
    //初始化函数，用于为粒子开辟内存空间
void ZPSO_Partical::initial(int dimension)
    {
        if (_dimension != dimension && dimension)
        {
            //需要重新分配内存
            if (_dimension)
            {
                //消除已有内存
                delete[]_position;
                delete[]_velocity;
                delete[]_bestPosition;
            }
            //开辟新内存
            _dimension = dimension;
            _position = new float[_dimension];
            _velocity = new float[_dimension];
            _bestPosition = new float[_dimension];
        }
    }

		    //复制函数，用于粒子间的复制操作
void ZPSO_Partical::copy(ZPSO_Partical& partical)
    {
        this->initial(partical._dimension);
        for (int i = 0; i < _dimension; i++)
        {
            _position[i] = partical._position[i];
            _velocity[i] = partical._velocity[i];
            _bestPosition[i] = partical._bestPosition[i];
            _fitness = partical._fitness;
            _bestFitness = partical._bestFitness;
        }
    }
	
		
void ZPSO_Algorithm::PSO_SetParam(float* positionMinValue, float* positionMaxValue,int dimension, int particalCount,
        float globalGuideCoe, float localGuideCoe,float maxSpeed)
{
        //初始化类内参数并分配内存
        _dimension = dimension;
        _positionMinValue = positionMinValue;
        _positionMaxValue = positionMaxValue;
        for (int i = 0; i < _dimension; i++)
        {
            _positionMinValue[i] = *(positionMinValue+i);
            _positionMaxValue[i] = *(positionMaxValue+i);
        }
        _particalCount = particalCount;
        _globalGuideCoe = globalGuideCoe;
        _localGuideCoe = localGuideCoe;
        _maxSpeed = maxSpeed;
        _particalSet = new ZPSO_Partical[_particalCount];
        for (int i = 0; i < _particalCount; i++)
            _particalSet[i].initial(_dimension);
        _globalBestPartical.initial(_dimension);
        //配置随机数种子
        srand((unsigned int)v->protocolLayer->getDriver()->getTimeStamp());
}

/***************************************************************
     * 函数名：refresh
     * 函数描述：计算粒子适应度并更新粒子个体最优位置与全局最优位置
     * 输入参数：void
     * 输出参数：void
***************************************************************/
void ZPSO_Algorithm::refresh()
    { 
        int globalBestParticalIndex = -1;
        for (int i = 0; i < _particalCount; i++)
        {
					//给每个粒子赋初始适应度和初始最佳适应度
            if (_particalSet[i]._fitness < _particalSet[i]._bestFitness)
            {
                //更新粒子的个体最优位置
                for (int j = 0; j < _dimension; j++)
                    {
											_particalSet[i]._bestPosition[j] = _particalSet[i]._position[j];
										}
                _particalSet[i]._bestFitness = _particalSet[i]._fitness;
                //是否更新全局最优解
                if (_particalSet[i]._bestFitness < _globalBestPartical._bestFitness)
                    globalBestParticalIndex = i;
            }
        }
        //更新全局最优粒子位置
        if (globalBestParticalIndex != -1)
				{_globalBestPartical.copy(_particalSet[globalBestParticalIndex]);}
				
    }
		
/***************************************************************
     * 函数名：randomlyInitial
     * 函数描述：随机初始化种群中粒子位置
     * 输入参数：void
     * 输出参数：void
***************************************************************/
void ZPSO_Algorithm::randomlyInitial()
{
        int globalBestParticalIndex = -1;
        //遍历所有粒子

        //初始化第0个粒子与全局最优粒子
        //初始化粒子位置与速度
        double velocityMod = 0;
        //遍历粒子的任一维度
        for (int j = 0; j < _particalSet[0]._dimension; j++)
        {
            //随机初始化粒子位置与最佳位置
            double tempVal = _positionMinValue[j];
            tempVal += rand0_1() * (_positionMaxValue[j] - _positionMinValue[j]);
            _particalSet[0]._position[j] = tempVal;
            _particalSet[0]._bestPosition[j] = tempVal;
            //随机初始化粒子速度
            _particalSet[0]._velocity[j] = rand0_1();
            velocityMod += _particalSet[0]._velocity[j] * _particalSet[0]._velocity[j];
        }
        //粒子速度归化为随机大小v_mod
        double v_mod = rand0_1() * _maxSpeed;
        velocityMod = sqrt(velocityMod);
        for (int j = 0; j < _particalSet[0]._dimension; j++)
            _particalSet[0]._velocity[j] *= (v_mod / velocityMod);

//        //更新粒子初代适应度值与最佳适应度值
//        _particalSet[0]._fitness = FIRST_FITNESS;
//        _particalSet[0]._bestFitness = _particalSet[0]._fitness;
//        _globalBestPartical.copy(_particalSet[0]);

        //初始化1~_particalCount-1个粒子
        for (int i = 1; i < _particalCount; i++)
        {
            velocityMod = 0;
            //初始化粒子位置与速度
            //遍历粒子的任一维度
            for (int j = 0; j < _particalSet[i]._dimension; j++)
            {
                //随机初始化粒子位置与最佳位置
                double tempVal = _positionMinValue[j];
                tempVal += rand0_1() * (_positionMaxValue[j] - _positionMinValue[j]);
                _particalSet[i]._position[j] = tempVal;
                _particalSet[i]._bestPosition[j] = tempVal;
                //随机初始化粒子速度
                _particalSet[i]._velocity[j] = rand0_1();
                velocityMod += _particalSet[i]._velocity[j] * _particalSet[i]._velocity[j];
            }
            //粒子速度归化为随机大小v_mod
            v_mod = rand0_1() * _maxSpeed;
            velocityMod = sqrt(velocityMod);
            for (int j = 0; j < _particalSet[i]._dimension; j++)
                _particalSet[i]._velocity[j] *= (v_mod / velocityMod);

            //更新粒子初代适应度值与最佳适应度值
//            _particalSet[i]._fitness = _fitnessFunction(_particalSet[i]);
//            _particalSet[i]._bestFitness = FIRST_FITNESS;
//						 _globalBestPartical._bestFitness= _particalSet[i]._bestFitness;
//            if (_particalSet[i]._bestFitness > _globalBestPartical._bestFitness)
//                globalBestParticalIndex = i;
        }

        //更新粒子群全局最佳数据
//        if (globalBestParticalIndex != -1)
//            _globalBestPartical.copy(_particalSet[globalBestParticalIndex]);
}


//用上一次断电前的数据进行初始化
void ZPSO_Algorithm::Not_randomlyInitial(uint8_t case_num)
{
	//从flash读取上一次上电最后一轮的粒子位置及速度
	STMFLASH_ReadFloat(ADDR_FLASH_SECTOR_11,stl_partical ,sizeof (stl_partical )/4);
	memcpy(stl_p,stl_partical+case_num*(sizeof (stl_p)/4) ,sizeof (stl_p));
	memcpy(stl_v,stl_partical+(case_num +1)*(sizeof (stl_p)/4),sizeof (stl_v));

	for(int i=0;i<P_NUM;i++)
	{
		for(int j=0;j<P_DIMENSION ;j++)
		{
			_particalSet[i]._position[j]=stl_p[i][j];
			_particalSet[i]._velocity[j]=stl_v[i][j];
		}
	}
}
/***************************************************************
     * 函数名：update
     * 函数描述：更新粒子群粒子位置与适应度
     * 输入参数：
     * 输出参数：void
***************************************************************/
    void ZPSO_Algorithm::update(uint8_t case_num)
    {
        double v_mod;
        //遍历所有粒子
        for (int i = 0; i < _particalCount; i++)
        {
            //遍历所有维度
            v_mod = 0;
            double r1 = rand0_1();
            double r2 = rand0_1();
            for (int j = 0; j < _particalSet[i]._dimension; j++)
            { 
                //速度更新
                //全局最优位置加速度
                _particalSet[i]._velocity[j] += _globalGuideCoe * r1 * (_globalBestPartical._bestPosition[j] - _particalSet[i]._position[j]);
                //个体局部最优位置加速度
                _particalSet[i]._velocity[j] += _localGuideCoe * r2 * (_particalSet[i]._bestPosition[j] - _particalSet[i]._position[j]);
                //粒子速度模二
                v_mod += _particalSet[i]._velocity[j] * _particalSet[i]._velocity[j];
							  stl_v[i][j]=_particalSet[i]._velocity[j];
							
            }
            //粒子速度受限
            v_mod = sqrt(v_mod);
            if (v_mod > _maxSpeed)
                for (int j = 0; j < _particalSet[i]._dimension; j++)
                    _particalSet[i]._velocity[j] *= (_maxSpeed / v_mod);
            //位置更新
            for (int j = 0; j < _particalSet[i]._dimension; j++)
            {
                _particalSet[i]._position[j] += _particalSet[i]._velocity[j];
                //粒子位置受限
                if (_particalSet[i]._position[j] < _positionMinValue[j])
                    _particalSet[i]._position[j] = _positionMinValue[j];
                else if (_particalSet[i]._position[j] > _positionMaxValue[j])
                    _particalSet[i]._position[j] = _positionMaxValue[j];
								stl_p[i][j]=_particalSet[i]._position [j];
            }
        }
				//将粒子群中各粒子的位置和速度赋给一个一维数组
				memcpy(stl_partical+case_num*(sizeof(stl_p)/4) ,stl_p,sizeof(stl_p));
				memcpy(stl_partical+(case_num+1)*(sizeof(stl_p)/4),stl_v,sizeof(stl_v));
				

        //更新粒子群适应度
        //this->refresh();
}


/***************************************************************
     * 函数名：assign_Fit
     * 函数描述：更新粒子群粒子适应度和最优粒子的适应度
     * 输入参数：adrc环
     * 输出参数：void
***************************************************************/
void ZPSO_Algorithm::assign_Fit(Fhan_Data*fhan_data)
{
	   //粒子适应度赋值
		 _particalSet[this->pso_Cnt]._fitness = fhan_data->total_e;
	   //初代最优粒子适应度及位置赋值
			if(Run_once_flag==0||(_globalBestPartical._bestFitness==0))
					{
						_globalBestPartical._bestFitness=_particalSet[this->pso_Cnt]._fitness;
						for(int i=0;i++;i<_dimension)
						{
						_globalBestPartical._position[i]=_particalSet[this->pso_Cnt]._position[i];
						}
					}
			//初代粒子最优适应度赋值
			else if(Run_once_flag<_particalCount)
					{
						_particalSet[this->pso_Cnt]._bestFitness=_particalSet[this->pso_Cnt]._fitness;
					}
		Run_once_flag++;
					if(Run_once_flag>100)
					{Run_once_flag=(_particalCount+1);}///避免溢出
}

void adrc_pso_SetParam(Fhan_Data*fhan_Input,ZPSO_Algorithm*pso_Input)
{
	fhan_Input->total_e=0;
	// fhan_Input->w=pso_Input->_particalSet[pso_Input ->pso_Cnt]._position[0];
//	fhan_Input->b0=pso_Input->_particalSet[pso_Input ->pso_Cnt]._position[1];
	fhan_Input->beta_1=pso_Input->_particalSet[pso_Input ->pso_Cnt]._position[1];
	fhan_Input->beta_2=pso_Input->_particalSet[pso_Input ->pso_Cnt]._position[2];
	pso_Input ->pso_Cnt++;

}

void Set_Best_Param(Fhan_Data*fhan_Input,ZPSO_Partical*pso_Input)
{
	// fhan_Input->w=pso_Input->_position[0];
	fhan_Input->beta_1=pso_Input->_position[1];
	fhan_Input->beta_2=pso_Input->_position[2];
}

