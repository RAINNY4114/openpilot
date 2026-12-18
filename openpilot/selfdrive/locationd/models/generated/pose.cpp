#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_1781437850168384965) {
   out_1781437850168384965[0] = delta_x[0] + nom_x[0];
   out_1781437850168384965[1] = delta_x[1] + nom_x[1];
   out_1781437850168384965[2] = delta_x[2] + nom_x[2];
   out_1781437850168384965[3] = delta_x[3] + nom_x[3];
   out_1781437850168384965[4] = delta_x[4] + nom_x[4];
   out_1781437850168384965[5] = delta_x[5] + nom_x[5];
   out_1781437850168384965[6] = delta_x[6] + nom_x[6];
   out_1781437850168384965[7] = delta_x[7] + nom_x[7];
   out_1781437850168384965[8] = delta_x[8] + nom_x[8];
   out_1781437850168384965[9] = delta_x[9] + nom_x[9];
   out_1781437850168384965[10] = delta_x[10] + nom_x[10];
   out_1781437850168384965[11] = delta_x[11] + nom_x[11];
   out_1781437850168384965[12] = delta_x[12] + nom_x[12];
   out_1781437850168384965[13] = delta_x[13] + nom_x[13];
   out_1781437850168384965[14] = delta_x[14] + nom_x[14];
   out_1781437850168384965[15] = delta_x[15] + nom_x[15];
   out_1781437850168384965[16] = delta_x[16] + nom_x[16];
   out_1781437850168384965[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_6392303590005086474) {
   out_6392303590005086474[0] = -nom_x[0] + true_x[0];
   out_6392303590005086474[1] = -nom_x[1] + true_x[1];
   out_6392303590005086474[2] = -nom_x[2] + true_x[2];
   out_6392303590005086474[3] = -nom_x[3] + true_x[3];
   out_6392303590005086474[4] = -nom_x[4] + true_x[4];
   out_6392303590005086474[5] = -nom_x[5] + true_x[5];
   out_6392303590005086474[6] = -nom_x[6] + true_x[6];
   out_6392303590005086474[7] = -nom_x[7] + true_x[7];
   out_6392303590005086474[8] = -nom_x[8] + true_x[8];
   out_6392303590005086474[9] = -nom_x[9] + true_x[9];
   out_6392303590005086474[10] = -nom_x[10] + true_x[10];
   out_6392303590005086474[11] = -nom_x[11] + true_x[11];
   out_6392303590005086474[12] = -nom_x[12] + true_x[12];
   out_6392303590005086474[13] = -nom_x[13] + true_x[13];
   out_6392303590005086474[14] = -nom_x[14] + true_x[14];
   out_6392303590005086474[15] = -nom_x[15] + true_x[15];
   out_6392303590005086474[16] = -nom_x[16] + true_x[16];
   out_6392303590005086474[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_3312114714591165980) {
   out_3312114714591165980[0] = 1.0;
   out_3312114714591165980[1] = 0.0;
   out_3312114714591165980[2] = 0.0;
   out_3312114714591165980[3] = 0.0;
   out_3312114714591165980[4] = 0.0;
   out_3312114714591165980[5] = 0.0;
   out_3312114714591165980[6] = 0.0;
   out_3312114714591165980[7] = 0.0;
   out_3312114714591165980[8] = 0.0;
   out_3312114714591165980[9] = 0.0;
   out_3312114714591165980[10] = 0.0;
   out_3312114714591165980[11] = 0.0;
   out_3312114714591165980[12] = 0.0;
   out_3312114714591165980[13] = 0.0;
   out_3312114714591165980[14] = 0.0;
   out_3312114714591165980[15] = 0.0;
   out_3312114714591165980[16] = 0.0;
   out_3312114714591165980[17] = 0.0;
   out_3312114714591165980[18] = 0.0;
   out_3312114714591165980[19] = 1.0;
   out_3312114714591165980[20] = 0.0;
   out_3312114714591165980[21] = 0.0;
   out_3312114714591165980[22] = 0.0;
   out_3312114714591165980[23] = 0.0;
   out_3312114714591165980[24] = 0.0;
   out_3312114714591165980[25] = 0.0;
   out_3312114714591165980[26] = 0.0;
   out_3312114714591165980[27] = 0.0;
   out_3312114714591165980[28] = 0.0;
   out_3312114714591165980[29] = 0.0;
   out_3312114714591165980[30] = 0.0;
   out_3312114714591165980[31] = 0.0;
   out_3312114714591165980[32] = 0.0;
   out_3312114714591165980[33] = 0.0;
   out_3312114714591165980[34] = 0.0;
   out_3312114714591165980[35] = 0.0;
   out_3312114714591165980[36] = 0.0;
   out_3312114714591165980[37] = 0.0;
   out_3312114714591165980[38] = 1.0;
   out_3312114714591165980[39] = 0.0;
   out_3312114714591165980[40] = 0.0;
   out_3312114714591165980[41] = 0.0;
   out_3312114714591165980[42] = 0.0;
   out_3312114714591165980[43] = 0.0;
   out_3312114714591165980[44] = 0.0;
   out_3312114714591165980[45] = 0.0;
   out_3312114714591165980[46] = 0.0;
   out_3312114714591165980[47] = 0.0;
   out_3312114714591165980[48] = 0.0;
   out_3312114714591165980[49] = 0.0;
   out_3312114714591165980[50] = 0.0;
   out_3312114714591165980[51] = 0.0;
   out_3312114714591165980[52] = 0.0;
   out_3312114714591165980[53] = 0.0;
   out_3312114714591165980[54] = 0.0;
   out_3312114714591165980[55] = 0.0;
   out_3312114714591165980[56] = 0.0;
   out_3312114714591165980[57] = 1.0;
   out_3312114714591165980[58] = 0.0;
   out_3312114714591165980[59] = 0.0;
   out_3312114714591165980[60] = 0.0;
   out_3312114714591165980[61] = 0.0;
   out_3312114714591165980[62] = 0.0;
   out_3312114714591165980[63] = 0.0;
   out_3312114714591165980[64] = 0.0;
   out_3312114714591165980[65] = 0.0;
   out_3312114714591165980[66] = 0.0;
   out_3312114714591165980[67] = 0.0;
   out_3312114714591165980[68] = 0.0;
   out_3312114714591165980[69] = 0.0;
   out_3312114714591165980[70] = 0.0;
   out_3312114714591165980[71] = 0.0;
   out_3312114714591165980[72] = 0.0;
   out_3312114714591165980[73] = 0.0;
   out_3312114714591165980[74] = 0.0;
   out_3312114714591165980[75] = 0.0;
   out_3312114714591165980[76] = 1.0;
   out_3312114714591165980[77] = 0.0;
   out_3312114714591165980[78] = 0.0;
   out_3312114714591165980[79] = 0.0;
   out_3312114714591165980[80] = 0.0;
   out_3312114714591165980[81] = 0.0;
   out_3312114714591165980[82] = 0.0;
   out_3312114714591165980[83] = 0.0;
   out_3312114714591165980[84] = 0.0;
   out_3312114714591165980[85] = 0.0;
   out_3312114714591165980[86] = 0.0;
   out_3312114714591165980[87] = 0.0;
   out_3312114714591165980[88] = 0.0;
   out_3312114714591165980[89] = 0.0;
   out_3312114714591165980[90] = 0.0;
   out_3312114714591165980[91] = 0.0;
   out_3312114714591165980[92] = 0.0;
   out_3312114714591165980[93] = 0.0;
   out_3312114714591165980[94] = 0.0;
   out_3312114714591165980[95] = 1.0;
   out_3312114714591165980[96] = 0.0;
   out_3312114714591165980[97] = 0.0;
   out_3312114714591165980[98] = 0.0;
   out_3312114714591165980[99] = 0.0;
   out_3312114714591165980[100] = 0.0;
   out_3312114714591165980[101] = 0.0;
   out_3312114714591165980[102] = 0.0;
   out_3312114714591165980[103] = 0.0;
   out_3312114714591165980[104] = 0.0;
   out_3312114714591165980[105] = 0.0;
   out_3312114714591165980[106] = 0.0;
   out_3312114714591165980[107] = 0.0;
   out_3312114714591165980[108] = 0.0;
   out_3312114714591165980[109] = 0.0;
   out_3312114714591165980[110] = 0.0;
   out_3312114714591165980[111] = 0.0;
   out_3312114714591165980[112] = 0.0;
   out_3312114714591165980[113] = 0.0;
   out_3312114714591165980[114] = 1.0;
   out_3312114714591165980[115] = 0.0;
   out_3312114714591165980[116] = 0.0;
   out_3312114714591165980[117] = 0.0;
   out_3312114714591165980[118] = 0.0;
   out_3312114714591165980[119] = 0.0;
   out_3312114714591165980[120] = 0.0;
   out_3312114714591165980[121] = 0.0;
   out_3312114714591165980[122] = 0.0;
   out_3312114714591165980[123] = 0.0;
   out_3312114714591165980[124] = 0.0;
   out_3312114714591165980[125] = 0.0;
   out_3312114714591165980[126] = 0.0;
   out_3312114714591165980[127] = 0.0;
   out_3312114714591165980[128] = 0.0;
   out_3312114714591165980[129] = 0.0;
   out_3312114714591165980[130] = 0.0;
   out_3312114714591165980[131] = 0.0;
   out_3312114714591165980[132] = 0.0;
   out_3312114714591165980[133] = 1.0;
   out_3312114714591165980[134] = 0.0;
   out_3312114714591165980[135] = 0.0;
   out_3312114714591165980[136] = 0.0;
   out_3312114714591165980[137] = 0.0;
   out_3312114714591165980[138] = 0.0;
   out_3312114714591165980[139] = 0.0;
   out_3312114714591165980[140] = 0.0;
   out_3312114714591165980[141] = 0.0;
   out_3312114714591165980[142] = 0.0;
   out_3312114714591165980[143] = 0.0;
   out_3312114714591165980[144] = 0.0;
   out_3312114714591165980[145] = 0.0;
   out_3312114714591165980[146] = 0.0;
   out_3312114714591165980[147] = 0.0;
   out_3312114714591165980[148] = 0.0;
   out_3312114714591165980[149] = 0.0;
   out_3312114714591165980[150] = 0.0;
   out_3312114714591165980[151] = 0.0;
   out_3312114714591165980[152] = 1.0;
   out_3312114714591165980[153] = 0.0;
   out_3312114714591165980[154] = 0.0;
   out_3312114714591165980[155] = 0.0;
   out_3312114714591165980[156] = 0.0;
   out_3312114714591165980[157] = 0.0;
   out_3312114714591165980[158] = 0.0;
   out_3312114714591165980[159] = 0.0;
   out_3312114714591165980[160] = 0.0;
   out_3312114714591165980[161] = 0.0;
   out_3312114714591165980[162] = 0.0;
   out_3312114714591165980[163] = 0.0;
   out_3312114714591165980[164] = 0.0;
   out_3312114714591165980[165] = 0.0;
   out_3312114714591165980[166] = 0.0;
   out_3312114714591165980[167] = 0.0;
   out_3312114714591165980[168] = 0.0;
   out_3312114714591165980[169] = 0.0;
   out_3312114714591165980[170] = 0.0;
   out_3312114714591165980[171] = 1.0;
   out_3312114714591165980[172] = 0.0;
   out_3312114714591165980[173] = 0.0;
   out_3312114714591165980[174] = 0.0;
   out_3312114714591165980[175] = 0.0;
   out_3312114714591165980[176] = 0.0;
   out_3312114714591165980[177] = 0.0;
   out_3312114714591165980[178] = 0.0;
   out_3312114714591165980[179] = 0.0;
   out_3312114714591165980[180] = 0.0;
   out_3312114714591165980[181] = 0.0;
   out_3312114714591165980[182] = 0.0;
   out_3312114714591165980[183] = 0.0;
   out_3312114714591165980[184] = 0.0;
   out_3312114714591165980[185] = 0.0;
   out_3312114714591165980[186] = 0.0;
   out_3312114714591165980[187] = 0.0;
   out_3312114714591165980[188] = 0.0;
   out_3312114714591165980[189] = 0.0;
   out_3312114714591165980[190] = 1.0;
   out_3312114714591165980[191] = 0.0;
   out_3312114714591165980[192] = 0.0;
   out_3312114714591165980[193] = 0.0;
   out_3312114714591165980[194] = 0.0;
   out_3312114714591165980[195] = 0.0;
   out_3312114714591165980[196] = 0.0;
   out_3312114714591165980[197] = 0.0;
   out_3312114714591165980[198] = 0.0;
   out_3312114714591165980[199] = 0.0;
   out_3312114714591165980[200] = 0.0;
   out_3312114714591165980[201] = 0.0;
   out_3312114714591165980[202] = 0.0;
   out_3312114714591165980[203] = 0.0;
   out_3312114714591165980[204] = 0.0;
   out_3312114714591165980[205] = 0.0;
   out_3312114714591165980[206] = 0.0;
   out_3312114714591165980[207] = 0.0;
   out_3312114714591165980[208] = 0.0;
   out_3312114714591165980[209] = 1.0;
   out_3312114714591165980[210] = 0.0;
   out_3312114714591165980[211] = 0.0;
   out_3312114714591165980[212] = 0.0;
   out_3312114714591165980[213] = 0.0;
   out_3312114714591165980[214] = 0.0;
   out_3312114714591165980[215] = 0.0;
   out_3312114714591165980[216] = 0.0;
   out_3312114714591165980[217] = 0.0;
   out_3312114714591165980[218] = 0.0;
   out_3312114714591165980[219] = 0.0;
   out_3312114714591165980[220] = 0.0;
   out_3312114714591165980[221] = 0.0;
   out_3312114714591165980[222] = 0.0;
   out_3312114714591165980[223] = 0.0;
   out_3312114714591165980[224] = 0.0;
   out_3312114714591165980[225] = 0.0;
   out_3312114714591165980[226] = 0.0;
   out_3312114714591165980[227] = 0.0;
   out_3312114714591165980[228] = 1.0;
   out_3312114714591165980[229] = 0.0;
   out_3312114714591165980[230] = 0.0;
   out_3312114714591165980[231] = 0.0;
   out_3312114714591165980[232] = 0.0;
   out_3312114714591165980[233] = 0.0;
   out_3312114714591165980[234] = 0.0;
   out_3312114714591165980[235] = 0.0;
   out_3312114714591165980[236] = 0.0;
   out_3312114714591165980[237] = 0.0;
   out_3312114714591165980[238] = 0.0;
   out_3312114714591165980[239] = 0.0;
   out_3312114714591165980[240] = 0.0;
   out_3312114714591165980[241] = 0.0;
   out_3312114714591165980[242] = 0.0;
   out_3312114714591165980[243] = 0.0;
   out_3312114714591165980[244] = 0.0;
   out_3312114714591165980[245] = 0.0;
   out_3312114714591165980[246] = 0.0;
   out_3312114714591165980[247] = 1.0;
   out_3312114714591165980[248] = 0.0;
   out_3312114714591165980[249] = 0.0;
   out_3312114714591165980[250] = 0.0;
   out_3312114714591165980[251] = 0.0;
   out_3312114714591165980[252] = 0.0;
   out_3312114714591165980[253] = 0.0;
   out_3312114714591165980[254] = 0.0;
   out_3312114714591165980[255] = 0.0;
   out_3312114714591165980[256] = 0.0;
   out_3312114714591165980[257] = 0.0;
   out_3312114714591165980[258] = 0.0;
   out_3312114714591165980[259] = 0.0;
   out_3312114714591165980[260] = 0.0;
   out_3312114714591165980[261] = 0.0;
   out_3312114714591165980[262] = 0.0;
   out_3312114714591165980[263] = 0.0;
   out_3312114714591165980[264] = 0.0;
   out_3312114714591165980[265] = 0.0;
   out_3312114714591165980[266] = 1.0;
   out_3312114714591165980[267] = 0.0;
   out_3312114714591165980[268] = 0.0;
   out_3312114714591165980[269] = 0.0;
   out_3312114714591165980[270] = 0.0;
   out_3312114714591165980[271] = 0.0;
   out_3312114714591165980[272] = 0.0;
   out_3312114714591165980[273] = 0.0;
   out_3312114714591165980[274] = 0.0;
   out_3312114714591165980[275] = 0.0;
   out_3312114714591165980[276] = 0.0;
   out_3312114714591165980[277] = 0.0;
   out_3312114714591165980[278] = 0.0;
   out_3312114714591165980[279] = 0.0;
   out_3312114714591165980[280] = 0.0;
   out_3312114714591165980[281] = 0.0;
   out_3312114714591165980[282] = 0.0;
   out_3312114714591165980[283] = 0.0;
   out_3312114714591165980[284] = 0.0;
   out_3312114714591165980[285] = 1.0;
   out_3312114714591165980[286] = 0.0;
   out_3312114714591165980[287] = 0.0;
   out_3312114714591165980[288] = 0.0;
   out_3312114714591165980[289] = 0.0;
   out_3312114714591165980[290] = 0.0;
   out_3312114714591165980[291] = 0.0;
   out_3312114714591165980[292] = 0.0;
   out_3312114714591165980[293] = 0.0;
   out_3312114714591165980[294] = 0.0;
   out_3312114714591165980[295] = 0.0;
   out_3312114714591165980[296] = 0.0;
   out_3312114714591165980[297] = 0.0;
   out_3312114714591165980[298] = 0.0;
   out_3312114714591165980[299] = 0.0;
   out_3312114714591165980[300] = 0.0;
   out_3312114714591165980[301] = 0.0;
   out_3312114714591165980[302] = 0.0;
   out_3312114714591165980[303] = 0.0;
   out_3312114714591165980[304] = 1.0;
   out_3312114714591165980[305] = 0.0;
   out_3312114714591165980[306] = 0.0;
   out_3312114714591165980[307] = 0.0;
   out_3312114714591165980[308] = 0.0;
   out_3312114714591165980[309] = 0.0;
   out_3312114714591165980[310] = 0.0;
   out_3312114714591165980[311] = 0.0;
   out_3312114714591165980[312] = 0.0;
   out_3312114714591165980[313] = 0.0;
   out_3312114714591165980[314] = 0.0;
   out_3312114714591165980[315] = 0.0;
   out_3312114714591165980[316] = 0.0;
   out_3312114714591165980[317] = 0.0;
   out_3312114714591165980[318] = 0.0;
   out_3312114714591165980[319] = 0.0;
   out_3312114714591165980[320] = 0.0;
   out_3312114714591165980[321] = 0.0;
   out_3312114714591165980[322] = 0.0;
   out_3312114714591165980[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1982319541855521272) {
   out_1982319541855521272[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1982319541855521272[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1982319541855521272[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1982319541855521272[3] = dt*state[12] + state[3];
   out_1982319541855521272[4] = dt*state[13] + state[4];
   out_1982319541855521272[5] = dt*state[14] + state[5];
   out_1982319541855521272[6] = state[6];
   out_1982319541855521272[7] = state[7];
   out_1982319541855521272[8] = state[8];
   out_1982319541855521272[9] = state[9];
   out_1982319541855521272[10] = state[10];
   out_1982319541855521272[11] = state[11];
   out_1982319541855521272[12] = state[12];
   out_1982319541855521272[13] = state[13];
   out_1982319541855521272[14] = state[14];
   out_1982319541855521272[15] = state[15];
   out_1982319541855521272[16] = state[16];
   out_1982319541855521272[17] = state[17];
}
void F_fun(double *state, double dt, double *out_3559714473661462881) {
   out_3559714473661462881[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_3559714473661462881[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_3559714473661462881[2] = 0;
   out_3559714473661462881[3] = 0;
   out_3559714473661462881[4] = 0;
   out_3559714473661462881[5] = 0;
   out_3559714473661462881[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_3559714473661462881[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_3559714473661462881[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_3559714473661462881[9] = 0;
   out_3559714473661462881[10] = 0;
   out_3559714473661462881[11] = 0;
   out_3559714473661462881[12] = 0;
   out_3559714473661462881[13] = 0;
   out_3559714473661462881[14] = 0;
   out_3559714473661462881[15] = 0;
   out_3559714473661462881[16] = 0;
   out_3559714473661462881[17] = 0;
   out_3559714473661462881[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_3559714473661462881[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_3559714473661462881[20] = 0;
   out_3559714473661462881[21] = 0;
   out_3559714473661462881[22] = 0;
   out_3559714473661462881[23] = 0;
   out_3559714473661462881[24] = 0;
   out_3559714473661462881[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_3559714473661462881[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_3559714473661462881[27] = 0;
   out_3559714473661462881[28] = 0;
   out_3559714473661462881[29] = 0;
   out_3559714473661462881[30] = 0;
   out_3559714473661462881[31] = 0;
   out_3559714473661462881[32] = 0;
   out_3559714473661462881[33] = 0;
   out_3559714473661462881[34] = 0;
   out_3559714473661462881[35] = 0;
   out_3559714473661462881[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_3559714473661462881[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_3559714473661462881[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_3559714473661462881[39] = 0;
   out_3559714473661462881[40] = 0;
   out_3559714473661462881[41] = 0;
   out_3559714473661462881[42] = 0;
   out_3559714473661462881[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_3559714473661462881[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_3559714473661462881[45] = 0;
   out_3559714473661462881[46] = 0;
   out_3559714473661462881[47] = 0;
   out_3559714473661462881[48] = 0;
   out_3559714473661462881[49] = 0;
   out_3559714473661462881[50] = 0;
   out_3559714473661462881[51] = 0;
   out_3559714473661462881[52] = 0;
   out_3559714473661462881[53] = 0;
   out_3559714473661462881[54] = 0;
   out_3559714473661462881[55] = 0;
   out_3559714473661462881[56] = 0;
   out_3559714473661462881[57] = 1;
   out_3559714473661462881[58] = 0;
   out_3559714473661462881[59] = 0;
   out_3559714473661462881[60] = 0;
   out_3559714473661462881[61] = 0;
   out_3559714473661462881[62] = 0;
   out_3559714473661462881[63] = 0;
   out_3559714473661462881[64] = 0;
   out_3559714473661462881[65] = 0;
   out_3559714473661462881[66] = dt;
   out_3559714473661462881[67] = 0;
   out_3559714473661462881[68] = 0;
   out_3559714473661462881[69] = 0;
   out_3559714473661462881[70] = 0;
   out_3559714473661462881[71] = 0;
   out_3559714473661462881[72] = 0;
   out_3559714473661462881[73] = 0;
   out_3559714473661462881[74] = 0;
   out_3559714473661462881[75] = 0;
   out_3559714473661462881[76] = 1;
   out_3559714473661462881[77] = 0;
   out_3559714473661462881[78] = 0;
   out_3559714473661462881[79] = 0;
   out_3559714473661462881[80] = 0;
   out_3559714473661462881[81] = 0;
   out_3559714473661462881[82] = 0;
   out_3559714473661462881[83] = 0;
   out_3559714473661462881[84] = 0;
   out_3559714473661462881[85] = dt;
   out_3559714473661462881[86] = 0;
   out_3559714473661462881[87] = 0;
   out_3559714473661462881[88] = 0;
   out_3559714473661462881[89] = 0;
   out_3559714473661462881[90] = 0;
   out_3559714473661462881[91] = 0;
   out_3559714473661462881[92] = 0;
   out_3559714473661462881[93] = 0;
   out_3559714473661462881[94] = 0;
   out_3559714473661462881[95] = 1;
   out_3559714473661462881[96] = 0;
   out_3559714473661462881[97] = 0;
   out_3559714473661462881[98] = 0;
   out_3559714473661462881[99] = 0;
   out_3559714473661462881[100] = 0;
   out_3559714473661462881[101] = 0;
   out_3559714473661462881[102] = 0;
   out_3559714473661462881[103] = 0;
   out_3559714473661462881[104] = dt;
   out_3559714473661462881[105] = 0;
   out_3559714473661462881[106] = 0;
   out_3559714473661462881[107] = 0;
   out_3559714473661462881[108] = 0;
   out_3559714473661462881[109] = 0;
   out_3559714473661462881[110] = 0;
   out_3559714473661462881[111] = 0;
   out_3559714473661462881[112] = 0;
   out_3559714473661462881[113] = 0;
   out_3559714473661462881[114] = 1;
   out_3559714473661462881[115] = 0;
   out_3559714473661462881[116] = 0;
   out_3559714473661462881[117] = 0;
   out_3559714473661462881[118] = 0;
   out_3559714473661462881[119] = 0;
   out_3559714473661462881[120] = 0;
   out_3559714473661462881[121] = 0;
   out_3559714473661462881[122] = 0;
   out_3559714473661462881[123] = 0;
   out_3559714473661462881[124] = 0;
   out_3559714473661462881[125] = 0;
   out_3559714473661462881[126] = 0;
   out_3559714473661462881[127] = 0;
   out_3559714473661462881[128] = 0;
   out_3559714473661462881[129] = 0;
   out_3559714473661462881[130] = 0;
   out_3559714473661462881[131] = 0;
   out_3559714473661462881[132] = 0;
   out_3559714473661462881[133] = 1;
   out_3559714473661462881[134] = 0;
   out_3559714473661462881[135] = 0;
   out_3559714473661462881[136] = 0;
   out_3559714473661462881[137] = 0;
   out_3559714473661462881[138] = 0;
   out_3559714473661462881[139] = 0;
   out_3559714473661462881[140] = 0;
   out_3559714473661462881[141] = 0;
   out_3559714473661462881[142] = 0;
   out_3559714473661462881[143] = 0;
   out_3559714473661462881[144] = 0;
   out_3559714473661462881[145] = 0;
   out_3559714473661462881[146] = 0;
   out_3559714473661462881[147] = 0;
   out_3559714473661462881[148] = 0;
   out_3559714473661462881[149] = 0;
   out_3559714473661462881[150] = 0;
   out_3559714473661462881[151] = 0;
   out_3559714473661462881[152] = 1;
   out_3559714473661462881[153] = 0;
   out_3559714473661462881[154] = 0;
   out_3559714473661462881[155] = 0;
   out_3559714473661462881[156] = 0;
   out_3559714473661462881[157] = 0;
   out_3559714473661462881[158] = 0;
   out_3559714473661462881[159] = 0;
   out_3559714473661462881[160] = 0;
   out_3559714473661462881[161] = 0;
   out_3559714473661462881[162] = 0;
   out_3559714473661462881[163] = 0;
   out_3559714473661462881[164] = 0;
   out_3559714473661462881[165] = 0;
   out_3559714473661462881[166] = 0;
   out_3559714473661462881[167] = 0;
   out_3559714473661462881[168] = 0;
   out_3559714473661462881[169] = 0;
   out_3559714473661462881[170] = 0;
   out_3559714473661462881[171] = 1;
   out_3559714473661462881[172] = 0;
   out_3559714473661462881[173] = 0;
   out_3559714473661462881[174] = 0;
   out_3559714473661462881[175] = 0;
   out_3559714473661462881[176] = 0;
   out_3559714473661462881[177] = 0;
   out_3559714473661462881[178] = 0;
   out_3559714473661462881[179] = 0;
   out_3559714473661462881[180] = 0;
   out_3559714473661462881[181] = 0;
   out_3559714473661462881[182] = 0;
   out_3559714473661462881[183] = 0;
   out_3559714473661462881[184] = 0;
   out_3559714473661462881[185] = 0;
   out_3559714473661462881[186] = 0;
   out_3559714473661462881[187] = 0;
   out_3559714473661462881[188] = 0;
   out_3559714473661462881[189] = 0;
   out_3559714473661462881[190] = 1;
   out_3559714473661462881[191] = 0;
   out_3559714473661462881[192] = 0;
   out_3559714473661462881[193] = 0;
   out_3559714473661462881[194] = 0;
   out_3559714473661462881[195] = 0;
   out_3559714473661462881[196] = 0;
   out_3559714473661462881[197] = 0;
   out_3559714473661462881[198] = 0;
   out_3559714473661462881[199] = 0;
   out_3559714473661462881[200] = 0;
   out_3559714473661462881[201] = 0;
   out_3559714473661462881[202] = 0;
   out_3559714473661462881[203] = 0;
   out_3559714473661462881[204] = 0;
   out_3559714473661462881[205] = 0;
   out_3559714473661462881[206] = 0;
   out_3559714473661462881[207] = 0;
   out_3559714473661462881[208] = 0;
   out_3559714473661462881[209] = 1;
   out_3559714473661462881[210] = 0;
   out_3559714473661462881[211] = 0;
   out_3559714473661462881[212] = 0;
   out_3559714473661462881[213] = 0;
   out_3559714473661462881[214] = 0;
   out_3559714473661462881[215] = 0;
   out_3559714473661462881[216] = 0;
   out_3559714473661462881[217] = 0;
   out_3559714473661462881[218] = 0;
   out_3559714473661462881[219] = 0;
   out_3559714473661462881[220] = 0;
   out_3559714473661462881[221] = 0;
   out_3559714473661462881[222] = 0;
   out_3559714473661462881[223] = 0;
   out_3559714473661462881[224] = 0;
   out_3559714473661462881[225] = 0;
   out_3559714473661462881[226] = 0;
   out_3559714473661462881[227] = 0;
   out_3559714473661462881[228] = 1;
   out_3559714473661462881[229] = 0;
   out_3559714473661462881[230] = 0;
   out_3559714473661462881[231] = 0;
   out_3559714473661462881[232] = 0;
   out_3559714473661462881[233] = 0;
   out_3559714473661462881[234] = 0;
   out_3559714473661462881[235] = 0;
   out_3559714473661462881[236] = 0;
   out_3559714473661462881[237] = 0;
   out_3559714473661462881[238] = 0;
   out_3559714473661462881[239] = 0;
   out_3559714473661462881[240] = 0;
   out_3559714473661462881[241] = 0;
   out_3559714473661462881[242] = 0;
   out_3559714473661462881[243] = 0;
   out_3559714473661462881[244] = 0;
   out_3559714473661462881[245] = 0;
   out_3559714473661462881[246] = 0;
   out_3559714473661462881[247] = 1;
   out_3559714473661462881[248] = 0;
   out_3559714473661462881[249] = 0;
   out_3559714473661462881[250] = 0;
   out_3559714473661462881[251] = 0;
   out_3559714473661462881[252] = 0;
   out_3559714473661462881[253] = 0;
   out_3559714473661462881[254] = 0;
   out_3559714473661462881[255] = 0;
   out_3559714473661462881[256] = 0;
   out_3559714473661462881[257] = 0;
   out_3559714473661462881[258] = 0;
   out_3559714473661462881[259] = 0;
   out_3559714473661462881[260] = 0;
   out_3559714473661462881[261] = 0;
   out_3559714473661462881[262] = 0;
   out_3559714473661462881[263] = 0;
   out_3559714473661462881[264] = 0;
   out_3559714473661462881[265] = 0;
   out_3559714473661462881[266] = 1;
   out_3559714473661462881[267] = 0;
   out_3559714473661462881[268] = 0;
   out_3559714473661462881[269] = 0;
   out_3559714473661462881[270] = 0;
   out_3559714473661462881[271] = 0;
   out_3559714473661462881[272] = 0;
   out_3559714473661462881[273] = 0;
   out_3559714473661462881[274] = 0;
   out_3559714473661462881[275] = 0;
   out_3559714473661462881[276] = 0;
   out_3559714473661462881[277] = 0;
   out_3559714473661462881[278] = 0;
   out_3559714473661462881[279] = 0;
   out_3559714473661462881[280] = 0;
   out_3559714473661462881[281] = 0;
   out_3559714473661462881[282] = 0;
   out_3559714473661462881[283] = 0;
   out_3559714473661462881[284] = 0;
   out_3559714473661462881[285] = 1;
   out_3559714473661462881[286] = 0;
   out_3559714473661462881[287] = 0;
   out_3559714473661462881[288] = 0;
   out_3559714473661462881[289] = 0;
   out_3559714473661462881[290] = 0;
   out_3559714473661462881[291] = 0;
   out_3559714473661462881[292] = 0;
   out_3559714473661462881[293] = 0;
   out_3559714473661462881[294] = 0;
   out_3559714473661462881[295] = 0;
   out_3559714473661462881[296] = 0;
   out_3559714473661462881[297] = 0;
   out_3559714473661462881[298] = 0;
   out_3559714473661462881[299] = 0;
   out_3559714473661462881[300] = 0;
   out_3559714473661462881[301] = 0;
   out_3559714473661462881[302] = 0;
   out_3559714473661462881[303] = 0;
   out_3559714473661462881[304] = 1;
   out_3559714473661462881[305] = 0;
   out_3559714473661462881[306] = 0;
   out_3559714473661462881[307] = 0;
   out_3559714473661462881[308] = 0;
   out_3559714473661462881[309] = 0;
   out_3559714473661462881[310] = 0;
   out_3559714473661462881[311] = 0;
   out_3559714473661462881[312] = 0;
   out_3559714473661462881[313] = 0;
   out_3559714473661462881[314] = 0;
   out_3559714473661462881[315] = 0;
   out_3559714473661462881[316] = 0;
   out_3559714473661462881[317] = 0;
   out_3559714473661462881[318] = 0;
   out_3559714473661462881[319] = 0;
   out_3559714473661462881[320] = 0;
   out_3559714473661462881[321] = 0;
   out_3559714473661462881[322] = 0;
   out_3559714473661462881[323] = 1;
}
void h_4(double *state, double *unused, double *out_8164295611538893561) {
   out_8164295611538893561[0] = state[6] + state[9];
   out_8164295611538893561[1] = state[7] + state[10];
   out_8164295611538893561[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_2535967092160792741) {
   out_2535967092160792741[0] = 0;
   out_2535967092160792741[1] = 0;
   out_2535967092160792741[2] = 0;
   out_2535967092160792741[3] = 0;
   out_2535967092160792741[4] = 0;
   out_2535967092160792741[5] = 0;
   out_2535967092160792741[6] = 1;
   out_2535967092160792741[7] = 0;
   out_2535967092160792741[8] = 0;
   out_2535967092160792741[9] = 1;
   out_2535967092160792741[10] = 0;
   out_2535967092160792741[11] = 0;
   out_2535967092160792741[12] = 0;
   out_2535967092160792741[13] = 0;
   out_2535967092160792741[14] = 0;
   out_2535967092160792741[15] = 0;
   out_2535967092160792741[16] = 0;
   out_2535967092160792741[17] = 0;
   out_2535967092160792741[18] = 0;
   out_2535967092160792741[19] = 0;
   out_2535967092160792741[20] = 0;
   out_2535967092160792741[21] = 0;
   out_2535967092160792741[22] = 0;
   out_2535967092160792741[23] = 0;
   out_2535967092160792741[24] = 0;
   out_2535967092160792741[25] = 1;
   out_2535967092160792741[26] = 0;
   out_2535967092160792741[27] = 0;
   out_2535967092160792741[28] = 1;
   out_2535967092160792741[29] = 0;
   out_2535967092160792741[30] = 0;
   out_2535967092160792741[31] = 0;
   out_2535967092160792741[32] = 0;
   out_2535967092160792741[33] = 0;
   out_2535967092160792741[34] = 0;
   out_2535967092160792741[35] = 0;
   out_2535967092160792741[36] = 0;
   out_2535967092160792741[37] = 0;
   out_2535967092160792741[38] = 0;
   out_2535967092160792741[39] = 0;
   out_2535967092160792741[40] = 0;
   out_2535967092160792741[41] = 0;
   out_2535967092160792741[42] = 0;
   out_2535967092160792741[43] = 0;
   out_2535967092160792741[44] = 1;
   out_2535967092160792741[45] = 0;
   out_2535967092160792741[46] = 0;
   out_2535967092160792741[47] = 1;
   out_2535967092160792741[48] = 0;
   out_2535967092160792741[49] = 0;
   out_2535967092160792741[50] = 0;
   out_2535967092160792741[51] = 0;
   out_2535967092160792741[52] = 0;
   out_2535967092160792741[53] = 0;
}
void h_10(double *state, double *unused, double *out_46457509104738825) {
   out_46457509104738825[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_46457509104738825[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_46457509104738825[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_7362561246143027650) {
   out_7362561246143027650[0] = 0;
   out_7362561246143027650[1] = 9.8100000000000005*cos(state[1]);
   out_7362561246143027650[2] = 0;
   out_7362561246143027650[3] = 0;
   out_7362561246143027650[4] = -state[8];
   out_7362561246143027650[5] = state[7];
   out_7362561246143027650[6] = 0;
   out_7362561246143027650[7] = state[5];
   out_7362561246143027650[8] = -state[4];
   out_7362561246143027650[9] = 0;
   out_7362561246143027650[10] = 0;
   out_7362561246143027650[11] = 0;
   out_7362561246143027650[12] = 1;
   out_7362561246143027650[13] = 0;
   out_7362561246143027650[14] = 0;
   out_7362561246143027650[15] = 1;
   out_7362561246143027650[16] = 0;
   out_7362561246143027650[17] = 0;
   out_7362561246143027650[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_7362561246143027650[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_7362561246143027650[20] = 0;
   out_7362561246143027650[21] = state[8];
   out_7362561246143027650[22] = 0;
   out_7362561246143027650[23] = -state[6];
   out_7362561246143027650[24] = -state[5];
   out_7362561246143027650[25] = 0;
   out_7362561246143027650[26] = state[3];
   out_7362561246143027650[27] = 0;
   out_7362561246143027650[28] = 0;
   out_7362561246143027650[29] = 0;
   out_7362561246143027650[30] = 0;
   out_7362561246143027650[31] = 1;
   out_7362561246143027650[32] = 0;
   out_7362561246143027650[33] = 0;
   out_7362561246143027650[34] = 1;
   out_7362561246143027650[35] = 0;
   out_7362561246143027650[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_7362561246143027650[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_7362561246143027650[38] = 0;
   out_7362561246143027650[39] = -state[7];
   out_7362561246143027650[40] = state[6];
   out_7362561246143027650[41] = 0;
   out_7362561246143027650[42] = state[4];
   out_7362561246143027650[43] = -state[3];
   out_7362561246143027650[44] = 0;
   out_7362561246143027650[45] = 0;
   out_7362561246143027650[46] = 0;
   out_7362561246143027650[47] = 0;
   out_7362561246143027650[48] = 0;
   out_7362561246143027650[49] = 0;
   out_7362561246143027650[50] = 1;
   out_7362561246143027650[51] = 0;
   out_7362561246143027650[52] = 0;
   out_7362561246143027650[53] = 1;
}
void h_13(double *state, double *unused, double *out_8530965293923350585) {
   out_8530965293923350585[0] = state[3];
   out_8530965293923350585[1] = state[4];
   out_8530965293923350585[2] = state[5];
}
void H_13(double *state, double *unused, double *out_676306733171540060) {
   out_676306733171540060[0] = 0;
   out_676306733171540060[1] = 0;
   out_676306733171540060[2] = 0;
   out_676306733171540060[3] = 1;
   out_676306733171540060[4] = 0;
   out_676306733171540060[5] = 0;
   out_676306733171540060[6] = 0;
   out_676306733171540060[7] = 0;
   out_676306733171540060[8] = 0;
   out_676306733171540060[9] = 0;
   out_676306733171540060[10] = 0;
   out_676306733171540060[11] = 0;
   out_676306733171540060[12] = 0;
   out_676306733171540060[13] = 0;
   out_676306733171540060[14] = 0;
   out_676306733171540060[15] = 0;
   out_676306733171540060[16] = 0;
   out_676306733171540060[17] = 0;
   out_676306733171540060[18] = 0;
   out_676306733171540060[19] = 0;
   out_676306733171540060[20] = 0;
   out_676306733171540060[21] = 0;
   out_676306733171540060[22] = 1;
   out_676306733171540060[23] = 0;
   out_676306733171540060[24] = 0;
   out_676306733171540060[25] = 0;
   out_676306733171540060[26] = 0;
   out_676306733171540060[27] = 0;
   out_676306733171540060[28] = 0;
   out_676306733171540060[29] = 0;
   out_676306733171540060[30] = 0;
   out_676306733171540060[31] = 0;
   out_676306733171540060[32] = 0;
   out_676306733171540060[33] = 0;
   out_676306733171540060[34] = 0;
   out_676306733171540060[35] = 0;
   out_676306733171540060[36] = 0;
   out_676306733171540060[37] = 0;
   out_676306733171540060[38] = 0;
   out_676306733171540060[39] = 0;
   out_676306733171540060[40] = 0;
   out_676306733171540060[41] = 1;
   out_676306733171540060[42] = 0;
   out_676306733171540060[43] = 0;
   out_676306733171540060[44] = 0;
   out_676306733171540060[45] = 0;
   out_676306733171540060[46] = 0;
   out_676306733171540060[47] = 0;
   out_676306733171540060[48] = 0;
   out_676306733171540060[49] = 0;
   out_676306733171540060[50] = 0;
   out_676306733171540060[51] = 0;
   out_676306733171540060[52] = 0;
   out_676306733171540060[53] = 0;
}
void h_14(double *state, double *unused, double *out_8162951494438401606) {
   out_8162951494438401606[0] = state[6];
   out_8162951494438401606[1] = state[7];
   out_8162951494438401606[2] = state[8];
}
void H_14(double *state, double *unused, double *out_1427273764178691788) {
   out_1427273764178691788[0] = 0;
   out_1427273764178691788[1] = 0;
   out_1427273764178691788[2] = 0;
   out_1427273764178691788[3] = 0;
   out_1427273764178691788[4] = 0;
   out_1427273764178691788[5] = 0;
   out_1427273764178691788[6] = 1;
   out_1427273764178691788[7] = 0;
   out_1427273764178691788[8] = 0;
   out_1427273764178691788[9] = 0;
   out_1427273764178691788[10] = 0;
   out_1427273764178691788[11] = 0;
   out_1427273764178691788[12] = 0;
   out_1427273764178691788[13] = 0;
   out_1427273764178691788[14] = 0;
   out_1427273764178691788[15] = 0;
   out_1427273764178691788[16] = 0;
   out_1427273764178691788[17] = 0;
   out_1427273764178691788[18] = 0;
   out_1427273764178691788[19] = 0;
   out_1427273764178691788[20] = 0;
   out_1427273764178691788[21] = 0;
   out_1427273764178691788[22] = 0;
   out_1427273764178691788[23] = 0;
   out_1427273764178691788[24] = 0;
   out_1427273764178691788[25] = 1;
   out_1427273764178691788[26] = 0;
   out_1427273764178691788[27] = 0;
   out_1427273764178691788[28] = 0;
   out_1427273764178691788[29] = 0;
   out_1427273764178691788[30] = 0;
   out_1427273764178691788[31] = 0;
   out_1427273764178691788[32] = 0;
   out_1427273764178691788[33] = 0;
   out_1427273764178691788[34] = 0;
   out_1427273764178691788[35] = 0;
   out_1427273764178691788[36] = 0;
   out_1427273764178691788[37] = 0;
   out_1427273764178691788[38] = 0;
   out_1427273764178691788[39] = 0;
   out_1427273764178691788[40] = 0;
   out_1427273764178691788[41] = 0;
   out_1427273764178691788[42] = 0;
   out_1427273764178691788[43] = 0;
   out_1427273764178691788[44] = 1;
   out_1427273764178691788[45] = 0;
   out_1427273764178691788[46] = 0;
   out_1427273764178691788[47] = 0;
   out_1427273764178691788[48] = 0;
   out_1427273764178691788[49] = 0;
   out_1427273764178691788[50] = 0;
   out_1427273764178691788[51] = 0;
   out_1427273764178691788[52] = 0;
   out_1427273764178691788[53] = 0;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_1781437850168384965) {
  err_fun(nom_x, delta_x, out_1781437850168384965);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6392303590005086474) {
  inv_err_fun(nom_x, true_x, out_6392303590005086474);
}
void pose_H_mod_fun(double *state, double *out_3312114714591165980) {
  H_mod_fun(state, out_3312114714591165980);
}
void pose_f_fun(double *state, double dt, double *out_1982319541855521272) {
  f_fun(state,  dt, out_1982319541855521272);
}
void pose_F_fun(double *state, double dt, double *out_3559714473661462881) {
  F_fun(state,  dt, out_3559714473661462881);
}
void pose_h_4(double *state, double *unused, double *out_8164295611538893561) {
  h_4(state, unused, out_8164295611538893561);
}
void pose_H_4(double *state, double *unused, double *out_2535967092160792741) {
  H_4(state, unused, out_2535967092160792741);
}
void pose_h_10(double *state, double *unused, double *out_46457509104738825) {
  h_10(state, unused, out_46457509104738825);
}
void pose_H_10(double *state, double *unused, double *out_7362561246143027650) {
  H_10(state, unused, out_7362561246143027650);
}
void pose_h_13(double *state, double *unused, double *out_8530965293923350585) {
  h_13(state, unused, out_8530965293923350585);
}
void pose_H_13(double *state, double *unused, double *out_676306733171540060) {
  H_13(state, unused, out_676306733171540060);
}
void pose_h_14(double *state, double *unused, double *out_8162951494438401606) {
  h_14(state, unused, out_8162951494438401606);
}
void pose_H_14(double *state, double *unused, double *out_1427273764178691788) {
  H_14(state, unused, out_1427273764178691788);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
