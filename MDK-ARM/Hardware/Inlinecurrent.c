//#include "main.h"
//#include "Inlinecurrent.h"

//#define _ADC_CONV    0.0008057f
//uint16_t Samp_volts[8];

//float _shunt_resistor = 0;
//float amp_gain = 0;
//float vlots_to_amps = 0;
//float gain_a, gain_b, gain_c;

//int A, B;
//void Set_Cur_Sensor(int Mot_num)
//{
//	if(Mot_num == 0)
//	{
//		A = 0;
//		B = 1;
//	}
//	else if(Mot_num == 1)
//	{
//		A = 2;
//		B = 3;
//	}
//	else if(Mot_num == 2)
//	{
//		A = 4;
//		B = 5;
//	}
//	else if(Mot_num == 3)
//	{
//		A = 6;
//		B = 7;
//	}
//}
//void AD_Init(void)
//{
////	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) &Samp_volts, 8);
//}	
//// ¡„∆ÆºÏ≤‚
//void DriftOffsets(struct Current_Sensor *Sensor)
//{
//	uint16_t detect_rounds = 1000;
//	for(int i = 0; i < detect_rounds; i++)
//	{
//		Sensor->offset_ia += Samp_volts[A]*_ADC_CONV;
//		Sensor->offset_ib += Samp_volts[B]*_ADC_CONV;
//	}
//	
//	Sensor->offset_ia = Sensor->offset_ia / detect_rounds;
//	Sensor->offset_ib = Sensor->offset_ib / detect_rounds;

//}
//void CurrSense_Init(struct Current_Sensor *Sensor)
//{
//	AD_Init();
//	DriftOffsets(Sensor);
//	
//	_shunt_resistor = 0.01; 
//	amp_gain = 300; 
//	
//	vlots_to_amps = 1.0f / _shunt_resistor / amp_gain;
//	
//	gain_a = vlots_to_amps * -1;
//	gain_b = vlots_to_amps * -1;
//	gain_c = vlots_to_amps;
//	
//}

//void GetPhaseCurrent(struct Current_Sensor *Sensor)
//{
////  struct Current_Sensor current;
//	Set_Cur_Sensor(Sensor->Sen_Num);
//	float tran_vol_a = (float)Samp_volts[A]*_ADC_CONV;
//	float tran_vol_b = (float)Samp_volts[B]*_ADC_CONV;
//	
//	Sensor->I_a = (tran_vol_a - Sensor->offset_ia)*gain_a;
//	Sensor->I_b = (tran_vol_b - Sensor->offset_ib)*gain_b;
//}
