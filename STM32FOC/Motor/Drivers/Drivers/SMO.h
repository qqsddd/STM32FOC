#ifndef __SMO_H
#define __SMO_H

typedef struct
{
		float ia;
		float ib;
		float ua;
		float ub;
}SMO_Input;

typedef struct
{
		float theta;             	// π¿≤‚Ω«∂»
		float e;
		float speed;							// π¿≤‚ÀŸ∂»
		float Ea;
		float Eb;
		float ed;
		float theta_pll;
		float speed_pll;
		float speed_pi;
}SMO_Output;

void SMO_Run(SMO_Input *SMO_input, SMO_Output *SMO_Output);
void SMO_Init(void);

#endif
