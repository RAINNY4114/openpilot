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
void err_fun(double *nom_x, double *delta_x, double *out_4609995699708209030) {
   out_4609995699708209030[0] = delta_x[0] + nom_x[0];
   out_4609995699708209030[1] = delta_x[1] + nom_x[1];
   out_4609995699708209030[2] = delta_x[2] + nom_x[2];
   out_4609995699708209030[3] = delta_x[3] + nom_x[3];
   out_4609995699708209030[4] = delta_x[4] + nom_x[4];
   out_4609995699708209030[5] = delta_x[5] + nom_x[5];
   out_4609995699708209030[6] = delta_x[6] + nom_x[6];
   out_4609995699708209030[7] = delta_x[7] + nom_x[7];
   out_4609995699708209030[8] = delta_x[8] + nom_x[8];
   out_4609995699708209030[9] = delta_x[9] + nom_x[9];
   out_4609995699708209030[10] = delta_x[10] + nom_x[10];
   out_4609995699708209030[11] = delta_x[11] + nom_x[11];
   out_4609995699708209030[12] = delta_x[12] + nom_x[12];
   out_4609995699708209030[13] = delta_x[13] + nom_x[13];
   out_4609995699708209030[14] = delta_x[14] + nom_x[14];
   out_4609995699708209030[15] = delta_x[15] + nom_x[15];
   out_4609995699708209030[16] = delta_x[16] + nom_x[16];
   out_4609995699708209030[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_846498770961814857) {
   out_846498770961814857[0] = -nom_x[0] + true_x[0];
   out_846498770961814857[1] = -nom_x[1] + true_x[1];
   out_846498770961814857[2] = -nom_x[2] + true_x[2];
   out_846498770961814857[3] = -nom_x[3] + true_x[3];
   out_846498770961814857[4] = -nom_x[4] + true_x[4];
   out_846498770961814857[5] = -nom_x[5] + true_x[5];
   out_846498770961814857[6] = -nom_x[6] + true_x[6];
   out_846498770961814857[7] = -nom_x[7] + true_x[7];
   out_846498770961814857[8] = -nom_x[8] + true_x[8];
   out_846498770961814857[9] = -nom_x[9] + true_x[9];
   out_846498770961814857[10] = -nom_x[10] + true_x[10];
   out_846498770961814857[11] = -nom_x[11] + true_x[11];
   out_846498770961814857[12] = -nom_x[12] + true_x[12];
   out_846498770961814857[13] = -nom_x[13] + true_x[13];
   out_846498770961814857[14] = -nom_x[14] + true_x[14];
   out_846498770961814857[15] = -nom_x[15] + true_x[15];
   out_846498770961814857[16] = -nom_x[16] + true_x[16];
   out_846498770961814857[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_8480508877315332921) {
   out_8480508877315332921[0] = 1.0;
   out_8480508877315332921[1] = 0.0;
   out_8480508877315332921[2] = 0.0;
   out_8480508877315332921[3] = 0.0;
   out_8480508877315332921[4] = 0.0;
   out_8480508877315332921[5] = 0.0;
   out_8480508877315332921[6] = 0.0;
   out_8480508877315332921[7] = 0.0;
   out_8480508877315332921[8] = 0.0;
   out_8480508877315332921[9] = 0.0;
   out_8480508877315332921[10] = 0.0;
   out_8480508877315332921[11] = 0.0;
   out_8480508877315332921[12] = 0.0;
   out_8480508877315332921[13] = 0.0;
   out_8480508877315332921[14] = 0.0;
   out_8480508877315332921[15] = 0.0;
   out_8480508877315332921[16] = 0.0;
   out_8480508877315332921[17] = 0.0;
   out_8480508877315332921[18] = 0.0;
   out_8480508877315332921[19] = 1.0;
   out_8480508877315332921[20] = 0.0;
   out_8480508877315332921[21] = 0.0;
   out_8480508877315332921[22] = 0.0;
   out_8480508877315332921[23] = 0.0;
   out_8480508877315332921[24] = 0.0;
   out_8480508877315332921[25] = 0.0;
   out_8480508877315332921[26] = 0.0;
   out_8480508877315332921[27] = 0.0;
   out_8480508877315332921[28] = 0.0;
   out_8480508877315332921[29] = 0.0;
   out_8480508877315332921[30] = 0.0;
   out_8480508877315332921[31] = 0.0;
   out_8480508877315332921[32] = 0.0;
   out_8480508877315332921[33] = 0.0;
   out_8480508877315332921[34] = 0.0;
   out_8480508877315332921[35] = 0.0;
   out_8480508877315332921[36] = 0.0;
   out_8480508877315332921[37] = 0.0;
   out_8480508877315332921[38] = 1.0;
   out_8480508877315332921[39] = 0.0;
   out_8480508877315332921[40] = 0.0;
   out_8480508877315332921[41] = 0.0;
   out_8480508877315332921[42] = 0.0;
   out_8480508877315332921[43] = 0.0;
   out_8480508877315332921[44] = 0.0;
   out_8480508877315332921[45] = 0.0;
   out_8480508877315332921[46] = 0.0;
   out_8480508877315332921[47] = 0.0;
   out_8480508877315332921[48] = 0.0;
   out_8480508877315332921[49] = 0.0;
   out_8480508877315332921[50] = 0.0;
   out_8480508877315332921[51] = 0.0;
   out_8480508877315332921[52] = 0.0;
   out_8480508877315332921[53] = 0.0;
   out_8480508877315332921[54] = 0.0;
   out_8480508877315332921[55] = 0.0;
   out_8480508877315332921[56] = 0.0;
   out_8480508877315332921[57] = 1.0;
   out_8480508877315332921[58] = 0.0;
   out_8480508877315332921[59] = 0.0;
   out_8480508877315332921[60] = 0.0;
   out_8480508877315332921[61] = 0.0;
   out_8480508877315332921[62] = 0.0;
   out_8480508877315332921[63] = 0.0;
   out_8480508877315332921[64] = 0.0;
   out_8480508877315332921[65] = 0.0;
   out_8480508877315332921[66] = 0.0;
   out_8480508877315332921[67] = 0.0;
   out_8480508877315332921[68] = 0.0;
   out_8480508877315332921[69] = 0.0;
   out_8480508877315332921[70] = 0.0;
   out_8480508877315332921[71] = 0.0;
   out_8480508877315332921[72] = 0.0;
   out_8480508877315332921[73] = 0.0;
   out_8480508877315332921[74] = 0.0;
   out_8480508877315332921[75] = 0.0;
   out_8480508877315332921[76] = 1.0;
   out_8480508877315332921[77] = 0.0;
   out_8480508877315332921[78] = 0.0;
   out_8480508877315332921[79] = 0.0;
   out_8480508877315332921[80] = 0.0;
   out_8480508877315332921[81] = 0.0;
   out_8480508877315332921[82] = 0.0;
   out_8480508877315332921[83] = 0.0;
   out_8480508877315332921[84] = 0.0;
   out_8480508877315332921[85] = 0.0;
   out_8480508877315332921[86] = 0.0;
   out_8480508877315332921[87] = 0.0;
   out_8480508877315332921[88] = 0.0;
   out_8480508877315332921[89] = 0.0;
   out_8480508877315332921[90] = 0.0;
   out_8480508877315332921[91] = 0.0;
   out_8480508877315332921[92] = 0.0;
   out_8480508877315332921[93] = 0.0;
   out_8480508877315332921[94] = 0.0;
   out_8480508877315332921[95] = 1.0;
   out_8480508877315332921[96] = 0.0;
   out_8480508877315332921[97] = 0.0;
   out_8480508877315332921[98] = 0.0;
   out_8480508877315332921[99] = 0.0;
   out_8480508877315332921[100] = 0.0;
   out_8480508877315332921[101] = 0.0;
   out_8480508877315332921[102] = 0.0;
   out_8480508877315332921[103] = 0.0;
   out_8480508877315332921[104] = 0.0;
   out_8480508877315332921[105] = 0.0;
   out_8480508877315332921[106] = 0.0;
   out_8480508877315332921[107] = 0.0;
   out_8480508877315332921[108] = 0.0;
   out_8480508877315332921[109] = 0.0;
   out_8480508877315332921[110] = 0.0;
   out_8480508877315332921[111] = 0.0;
   out_8480508877315332921[112] = 0.0;
   out_8480508877315332921[113] = 0.0;
   out_8480508877315332921[114] = 1.0;
   out_8480508877315332921[115] = 0.0;
   out_8480508877315332921[116] = 0.0;
   out_8480508877315332921[117] = 0.0;
   out_8480508877315332921[118] = 0.0;
   out_8480508877315332921[119] = 0.0;
   out_8480508877315332921[120] = 0.0;
   out_8480508877315332921[121] = 0.0;
   out_8480508877315332921[122] = 0.0;
   out_8480508877315332921[123] = 0.0;
   out_8480508877315332921[124] = 0.0;
   out_8480508877315332921[125] = 0.0;
   out_8480508877315332921[126] = 0.0;
   out_8480508877315332921[127] = 0.0;
   out_8480508877315332921[128] = 0.0;
   out_8480508877315332921[129] = 0.0;
   out_8480508877315332921[130] = 0.0;
   out_8480508877315332921[131] = 0.0;
   out_8480508877315332921[132] = 0.0;
   out_8480508877315332921[133] = 1.0;
   out_8480508877315332921[134] = 0.0;
   out_8480508877315332921[135] = 0.0;
   out_8480508877315332921[136] = 0.0;
   out_8480508877315332921[137] = 0.0;
   out_8480508877315332921[138] = 0.0;
   out_8480508877315332921[139] = 0.0;
   out_8480508877315332921[140] = 0.0;
   out_8480508877315332921[141] = 0.0;
   out_8480508877315332921[142] = 0.0;
   out_8480508877315332921[143] = 0.0;
   out_8480508877315332921[144] = 0.0;
   out_8480508877315332921[145] = 0.0;
   out_8480508877315332921[146] = 0.0;
   out_8480508877315332921[147] = 0.0;
   out_8480508877315332921[148] = 0.0;
   out_8480508877315332921[149] = 0.0;
   out_8480508877315332921[150] = 0.0;
   out_8480508877315332921[151] = 0.0;
   out_8480508877315332921[152] = 1.0;
   out_8480508877315332921[153] = 0.0;
   out_8480508877315332921[154] = 0.0;
   out_8480508877315332921[155] = 0.0;
   out_8480508877315332921[156] = 0.0;
   out_8480508877315332921[157] = 0.0;
   out_8480508877315332921[158] = 0.0;
   out_8480508877315332921[159] = 0.0;
   out_8480508877315332921[160] = 0.0;
   out_8480508877315332921[161] = 0.0;
   out_8480508877315332921[162] = 0.0;
   out_8480508877315332921[163] = 0.0;
   out_8480508877315332921[164] = 0.0;
   out_8480508877315332921[165] = 0.0;
   out_8480508877315332921[166] = 0.0;
   out_8480508877315332921[167] = 0.0;
   out_8480508877315332921[168] = 0.0;
   out_8480508877315332921[169] = 0.0;
   out_8480508877315332921[170] = 0.0;
   out_8480508877315332921[171] = 1.0;
   out_8480508877315332921[172] = 0.0;
   out_8480508877315332921[173] = 0.0;
   out_8480508877315332921[174] = 0.0;
   out_8480508877315332921[175] = 0.0;
   out_8480508877315332921[176] = 0.0;
   out_8480508877315332921[177] = 0.0;
   out_8480508877315332921[178] = 0.0;
   out_8480508877315332921[179] = 0.0;
   out_8480508877315332921[180] = 0.0;
   out_8480508877315332921[181] = 0.0;
   out_8480508877315332921[182] = 0.0;
   out_8480508877315332921[183] = 0.0;
   out_8480508877315332921[184] = 0.0;
   out_8480508877315332921[185] = 0.0;
   out_8480508877315332921[186] = 0.0;
   out_8480508877315332921[187] = 0.0;
   out_8480508877315332921[188] = 0.0;
   out_8480508877315332921[189] = 0.0;
   out_8480508877315332921[190] = 1.0;
   out_8480508877315332921[191] = 0.0;
   out_8480508877315332921[192] = 0.0;
   out_8480508877315332921[193] = 0.0;
   out_8480508877315332921[194] = 0.0;
   out_8480508877315332921[195] = 0.0;
   out_8480508877315332921[196] = 0.0;
   out_8480508877315332921[197] = 0.0;
   out_8480508877315332921[198] = 0.0;
   out_8480508877315332921[199] = 0.0;
   out_8480508877315332921[200] = 0.0;
   out_8480508877315332921[201] = 0.0;
   out_8480508877315332921[202] = 0.0;
   out_8480508877315332921[203] = 0.0;
   out_8480508877315332921[204] = 0.0;
   out_8480508877315332921[205] = 0.0;
   out_8480508877315332921[206] = 0.0;
   out_8480508877315332921[207] = 0.0;
   out_8480508877315332921[208] = 0.0;
   out_8480508877315332921[209] = 1.0;
   out_8480508877315332921[210] = 0.0;
   out_8480508877315332921[211] = 0.0;
   out_8480508877315332921[212] = 0.0;
   out_8480508877315332921[213] = 0.0;
   out_8480508877315332921[214] = 0.0;
   out_8480508877315332921[215] = 0.0;
   out_8480508877315332921[216] = 0.0;
   out_8480508877315332921[217] = 0.0;
   out_8480508877315332921[218] = 0.0;
   out_8480508877315332921[219] = 0.0;
   out_8480508877315332921[220] = 0.0;
   out_8480508877315332921[221] = 0.0;
   out_8480508877315332921[222] = 0.0;
   out_8480508877315332921[223] = 0.0;
   out_8480508877315332921[224] = 0.0;
   out_8480508877315332921[225] = 0.0;
   out_8480508877315332921[226] = 0.0;
   out_8480508877315332921[227] = 0.0;
   out_8480508877315332921[228] = 1.0;
   out_8480508877315332921[229] = 0.0;
   out_8480508877315332921[230] = 0.0;
   out_8480508877315332921[231] = 0.0;
   out_8480508877315332921[232] = 0.0;
   out_8480508877315332921[233] = 0.0;
   out_8480508877315332921[234] = 0.0;
   out_8480508877315332921[235] = 0.0;
   out_8480508877315332921[236] = 0.0;
   out_8480508877315332921[237] = 0.0;
   out_8480508877315332921[238] = 0.0;
   out_8480508877315332921[239] = 0.0;
   out_8480508877315332921[240] = 0.0;
   out_8480508877315332921[241] = 0.0;
   out_8480508877315332921[242] = 0.0;
   out_8480508877315332921[243] = 0.0;
   out_8480508877315332921[244] = 0.0;
   out_8480508877315332921[245] = 0.0;
   out_8480508877315332921[246] = 0.0;
   out_8480508877315332921[247] = 1.0;
   out_8480508877315332921[248] = 0.0;
   out_8480508877315332921[249] = 0.0;
   out_8480508877315332921[250] = 0.0;
   out_8480508877315332921[251] = 0.0;
   out_8480508877315332921[252] = 0.0;
   out_8480508877315332921[253] = 0.0;
   out_8480508877315332921[254] = 0.0;
   out_8480508877315332921[255] = 0.0;
   out_8480508877315332921[256] = 0.0;
   out_8480508877315332921[257] = 0.0;
   out_8480508877315332921[258] = 0.0;
   out_8480508877315332921[259] = 0.0;
   out_8480508877315332921[260] = 0.0;
   out_8480508877315332921[261] = 0.0;
   out_8480508877315332921[262] = 0.0;
   out_8480508877315332921[263] = 0.0;
   out_8480508877315332921[264] = 0.0;
   out_8480508877315332921[265] = 0.0;
   out_8480508877315332921[266] = 1.0;
   out_8480508877315332921[267] = 0.0;
   out_8480508877315332921[268] = 0.0;
   out_8480508877315332921[269] = 0.0;
   out_8480508877315332921[270] = 0.0;
   out_8480508877315332921[271] = 0.0;
   out_8480508877315332921[272] = 0.0;
   out_8480508877315332921[273] = 0.0;
   out_8480508877315332921[274] = 0.0;
   out_8480508877315332921[275] = 0.0;
   out_8480508877315332921[276] = 0.0;
   out_8480508877315332921[277] = 0.0;
   out_8480508877315332921[278] = 0.0;
   out_8480508877315332921[279] = 0.0;
   out_8480508877315332921[280] = 0.0;
   out_8480508877315332921[281] = 0.0;
   out_8480508877315332921[282] = 0.0;
   out_8480508877315332921[283] = 0.0;
   out_8480508877315332921[284] = 0.0;
   out_8480508877315332921[285] = 1.0;
   out_8480508877315332921[286] = 0.0;
   out_8480508877315332921[287] = 0.0;
   out_8480508877315332921[288] = 0.0;
   out_8480508877315332921[289] = 0.0;
   out_8480508877315332921[290] = 0.0;
   out_8480508877315332921[291] = 0.0;
   out_8480508877315332921[292] = 0.0;
   out_8480508877315332921[293] = 0.0;
   out_8480508877315332921[294] = 0.0;
   out_8480508877315332921[295] = 0.0;
   out_8480508877315332921[296] = 0.0;
   out_8480508877315332921[297] = 0.0;
   out_8480508877315332921[298] = 0.0;
   out_8480508877315332921[299] = 0.0;
   out_8480508877315332921[300] = 0.0;
   out_8480508877315332921[301] = 0.0;
   out_8480508877315332921[302] = 0.0;
   out_8480508877315332921[303] = 0.0;
   out_8480508877315332921[304] = 1.0;
   out_8480508877315332921[305] = 0.0;
   out_8480508877315332921[306] = 0.0;
   out_8480508877315332921[307] = 0.0;
   out_8480508877315332921[308] = 0.0;
   out_8480508877315332921[309] = 0.0;
   out_8480508877315332921[310] = 0.0;
   out_8480508877315332921[311] = 0.0;
   out_8480508877315332921[312] = 0.0;
   out_8480508877315332921[313] = 0.0;
   out_8480508877315332921[314] = 0.0;
   out_8480508877315332921[315] = 0.0;
   out_8480508877315332921[316] = 0.0;
   out_8480508877315332921[317] = 0.0;
   out_8480508877315332921[318] = 0.0;
   out_8480508877315332921[319] = 0.0;
   out_8480508877315332921[320] = 0.0;
   out_8480508877315332921[321] = 0.0;
   out_8480508877315332921[322] = 0.0;
   out_8480508877315332921[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_3924421773068758435) {
   out_3924421773068758435[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_3924421773068758435[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_3924421773068758435[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_3924421773068758435[3] = dt*state[12] + state[3];
   out_3924421773068758435[4] = dt*state[13] + state[4];
   out_3924421773068758435[5] = dt*state[14] + state[5];
   out_3924421773068758435[6] = state[6];
   out_3924421773068758435[7] = state[7];
   out_3924421773068758435[8] = state[8];
   out_3924421773068758435[9] = state[9];
   out_3924421773068758435[10] = state[10];
   out_3924421773068758435[11] = state[11];
   out_3924421773068758435[12] = state[12];
   out_3924421773068758435[13] = state[13];
   out_3924421773068758435[14] = state[14];
   out_3924421773068758435[15] = state[15];
   out_3924421773068758435[16] = state[16];
   out_3924421773068758435[17] = state[17];
}
void F_fun(double *state, double dt, double *out_4389506787646319273) {
   out_4389506787646319273[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_4389506787646319273[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_4389506787646319273[2] = 0;
   out_4389506787646319273[3] = 0;
   out_4389506787646319273[4] = 0;
   out_4389506787646319273[5] = 0;
   out_4389506787646319273[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_4389506787646319273[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_4389506787646319273[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_4389506787646319273[9] = 0;
   out_4389506787646319273[10] = 0;
   out_4389506787646319273[11] = 0;
   out_4389506787646319273[12] = 0;
   out_4389506787646319273[13] = 0;
   out_4389506787646319273[14] = 0;
   out_4389506787646319273[15] = 0;
   out_4389506787646319273[16] = 0;
   out_4389506787646319273[17] = 0;
   out_4389506787646319273[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_4389506787646319273[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_4389506787646319273[20] = 0;
   out_4389506787646319273[21] = 0;
   out_4389506787646319273[22] = 0;
   out_4389506787646319273[23] = 0;
   out_4389506787646319273[24] = 0;
   out_4389506787646319273[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_4389506787646319273[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_4389506787646319273[27] = 0;
   out_4389506787646319273[28] = 0;
   out_4389506787646319273[29] = 0;
   out_4389506787646319273[30] = 0;
   out_4389506787646319273[31] = 0;
   out_4389506787646319273[32] = 0;
   out_4389506787646319273[33] = 0;
   out_4389506787646319273[34] = 0;
   out_4389506787646319273[35] = 0;
   out_4389506787646319273[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_4389506787646319273[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_4389506787646319273[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_4389506787646319273[39] = 0;
   out_4389506787646319273[40] = 0;
   out_4389506787646319273[41] = 0;
   out_4389506787646319273[42] = 0;
   out_4389506787646319273[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_4389506787646319273[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_4389506787646319273[45] = 0;
   out_4389506787646319273[46] = 0;
   out_4389506787646319273[47] = 0;
   out_4389506787646319273[48] = 0;
   out_4389506787646319273[49] = 0;
   out_4389506787646319273[50] = 0;
   out_4389506787646319273[51] = 0;
   out_4389506787646319273[52] = 0;
   out_4389506787646319273[53] = 0;
   out_4389506787646319273[54] = 0;
   out_4389506787646319273[55] = 0;
   out_4389506787646319273[56] = 0;
   out_4389506787646319273[57] = 1;
   out_4389506787646319273[58] = 0;
   out_4389506787646319273[59] = 0;
   out_4389506787646319273[60] = 0;
   out_4389506787646319273[61] = 0;
   out_4389506787646319273[62] = 0;
   out_4389506787646319273[63] = 0;
   out_4389506787646319273[64] = 0;
   out_4389506787646319273[65] = 0;
   out_4389506787646319273[66] = dt;
   out_4389506787646319273[67] = 0;
   out_4389506787646319273[68] = 0;
   out_4389506787646319273[69] = 0;
   out_4389506787646319273[70] = 0;
   out_4389506787646319273[71] = 0;
   out_4389506787646319273[72] = 0;
   out_4389506787646319273[73] = 0;
   out_4389506787646319273[74] = 0;
   out_4389506787646319273[75] = 0;
   out_4389506787646319273[76] = 1;
   out_4389506787646319273[77] = 0;
   out_4389506787646319273[78] = 0;
   out_4389506787646319273[79] = 0;
   out_4389506787646319273[80] = 0;
   out_4389506787646319273[81] = 0;
   out_4389506787646319273[82] = 0;
   out_4389506787646319273[83] = 0;
   out_4389506787646319273[84] = 0;
   out_4389506787646319273[85] = dt;
   out_4389506787646319273[86] = 0;
   out_4389506787646319273[87] = 0;
   out_4389506787646319273[88] = 0;
   out_4389506787646319273[89] = 0;
   out_4389506787646319273[90] = 0;
   out_4389506787646319273[91] = 0;
   out_4389506787646319273[92] = 0;
   out_4389506787646319273[93] = 0;
   out_4389506787646319273[94] = 0;
   out_4389506787646319273[95] = 1;
   out_4389506787646319273[96] = 0;
   out_4389506787646319273[97] = 0;
   out_4389506787646319273[98] = 0;
   out_4389506787646319273[99] = 0;
   out_4389506787646319273[100] = 0;
   out_4389506787646319273[101] = 0;
   out_4389506787646319273[102] = 0;
   out_4389506787646319273[103] = 0;
   out_4389506787646319273[104] = dt;
   out_4389506787646319273[105] = 0;
   out_4389506787646319273[106] = 0;
   out_4389506787646319273[107] = 0;
   out_4389506787646319273[108] = 0;
   out_4389506787646319273[109] = 0;
   out_4389506787646319273[110] = 0;
   out_4389506787646319273[111] = 0;
   out_4389506787646319273[112] = 0;
   out_4389506787646319273[113] = 0;
   out_4389506787646319273[114] = 1;
   out_4389506787646319273[115] = 0;
   out_4389506787646319273[116] = 0;
   out_4389506787646319273[117] = 0;
   out_4389506787646319273[118] = 0;
   out_4389506787646319273[119] = 0;
   out_4389506787646319273[120] = 0;
   out_4389506787646319273[121] = 0;
   out_4389506787646319273[122] = 0;
   out_4389506787646319273[123] = 0;
   out_4389506787646319273[124] = 0;
   out_4389506787646319273[125] = 0;
   out_4389506787646319273[126] = 0;
   out_4389506787646319273[127] = 0;
   out_4389506787646319273[128] = 0;
   out_4389506787646319273[129] = 0;
   out_4389506787646319273[130] = 0;
   out_4389506787646319273[131] = 0;
   out_4389506787646319273[132] = 0;
   out_4389506787646319273[133] = 1;
   out_4389506787646319273[134] = 0;
   out_4389506787646319273[135] = 0;
   out_4389506787646319273[136] = 0;
   out_4389506787646319273[137] = 0;
   out_4389506787646319273[138] = 0;
   out_4389506787646319273[139] = 0;
   out_4389506787646319273[140] = 0;
   out_4389506787646319273[141] = 0;
   out_4389506787646319273[142] = 0;
   out_4389506787646319273[143] = 0;
   out_4389506787646319273[144] = 0;
   out_4389506787646319273[145] = 0;
   out_4389506787646319273[146] = 0;
   out_4389506787646319273[147] = 0;
   out_4389506787646319273[148] = 0;
   out_4389506787646319273[149] = 0;
   out_4389506787646319273[150] = 0;
   out_4389506787646319273[151] = 0;
   out_4389506787646319273[152] = 1;
   out_4389506787646319273[153] = 0;
   out_4389506787646319273[154] = 0;
   out_4389506787646319273[155] = 0;
   out_4389506787646319273[156] = 0;
   out_4389506787646319273[157] = 0;
   out_4389506787646319273[158] = 0;
   out_4389506787646319273[159] = 0;
   out_4389506787646319273[160] = 0;
   out_4389506787646319273[161] = 0;
   out_4389506787646319273[162] = 0;
   out_4389506787646319273[163] = 0;
   out_4389506787646319273[164] = 0;
   out_4389506787646319273[165] = 0;
   out_4389506787646319273[166] = 0;
   out_4389506787646319273[167] = 0;
   out_4389506787646319273[168] = 0;
   out_4389506787646319273[169] = 0;
   out_4389506787646319273[170] = 0;
   out_4389506787646319273[171] = 1;
   out_4389506787646319273[172] = 0;
   out_4389506787646319273[173] = 0;
   out_4389506787646319273[174] = 0;
   out_4389506787646319273[175] = 0;
   out_4389506787646319273[176] = 0;
   out_4389506787646319273[177] = 0;
   out_4389506787646319273[178] = 0;
   out_4389506787646319273[179] = 0;
   out_4389506787646319273[180] = 0;
   out_4389506787646319273[181] = 0;
   out_4389506787646319273[182] = 0;
   out_4389506787646319273[183] = 0;
   out_4389506787646319273[184] = 0;
   out_4389506787646319273[185] = 0;
   out_4389506787646319273[186] = 0;
   out_4389506787646319273[187] = 0;
   out_4389506787646319273[188] = 0;
   out_4389506787646319273[189] = 0;
   out_4389506787646319273[190] = 1;
   out_4389506787646319273[191] = 0;
   out_4389506787646319273[192] = 0;
   out_4389506787646319273[193] = 0;
   out_4389506787646319273[194] = 0;
   out_4389506787646319273[195] = 0;
   out_4389506787646319273[196] = 0;
   out_4389506787646319273[197] = 0;
   out_4389506787646319273[198] = 0;
   out_4389506787646319273[199] = 0;
   out_4389506787646319273[200] = 0;
   out_4389506787646319273[201] = 0;
   out_4389506787646319273[202] = 0;
   out_4389506787646319273[203] = 0;
   out_4389506787646319273[204] = 0;
   out_4389506787646319273[205] = 0;
   out_4389506787646319273[206] = 0;
   out_4389506787646319273[207] = 0;
   out_4389506787646319273[208] = 0;
   out_4389506787646319273[209] = 1;
   out_4389506787646319273[210] = 0;
   out_4389506787646319273[211] = 0;
   out_4389506787646319273[212] = 0;
   out_4389506787646319273[213] = 0;
   out_4389506787646319273[214] = 0;
   out_4389506787646319273[215] = 0;
   out_4389506787646319273[216] = 0;
   out_4389506787646319273[217] = 0;
   out_4389506787646319273[218] = 0;
   out_4389506787646319273[219] = 0;
   out_4389506787646319273[220] = 0;
   out_4389506787646319273[221] = 0;
   out_4389506787646319273[222] = 0;
   out_4389506787646319273[223] = 0;
   out_4389506787646319273[224] = 0;
   out_4389506787646319273[225] = 0;
   out_4389506787646319273[226] = 0;
   out_4389506787646319273[227] = 0;
   out_4389506787646319273[228] = 1;
   out_4389506787646319273[229] = 0;
   out_4389506787646319273[230] = 0;
   out_4389506787646319273[231] = 0;
   out_4389506787646319273[232] = 0;
   out_4389506787646319273[233] = 0;
   out_4389506787646319273[234] = 0;
   out_4389506787646319273[235] = 0;
   out_4389506787646319273[236] = 0;
   out_4389506787646319273[237] = 0;
   out_4389506787646319273[238] = 0;
   out_4389506787646319273[239] = 0;
   out_4389506787646319273[240] = 0;
   out_4389506787646319273[241] = 0;
   out_4389506787646319273[242] = 0;
   out_4389506787646319273[243] = 0;
   out_4389506787646319273[244] = 0;
   out_4389506787646319273[245] = 0;
   out_4389506787646319273[246] = 0;
   out_4389506787646319273[247] = 1;
   out_4389506787646319273[248] = 0;
   out_4389506787646319273[249] = 0;
   out_4389506787646319273[250] = 0;
   out_4389506787646319273[251] = 0;
   out_4389506787646319273[252] = 0;
   out_4389506787646319273[253] = 0;
   out_4389506787646319273[254] = 0;
   out_4389506787646319273[255] = 0;
   out_4389506787646319273[256] = 0;
   out_4389506787646319273[257] = 0;
   out_4389506787646319273[258] = 0;
   out_4389506787646319273[259] = 0;
   out_4389506787646319273[260] = 0;
   out_4389506787646319273[261] = 0;
   out_4389506787646319273[262] = 0;
   out_4389506787646319273[263] = 0;
   out_4389506787646319273[264] = 0;
   out_4389506787646319273[265] = 0;
   out_4389506787646319273[266] = 1;
   out_4389506787646319273[267] = 0;
   out_4389506787646319273[268] = 0;
   out_4389506787646319273[269] = 0;
   out_4389506787646319273[270] = 0;
   out_4389506787646319273[271] = 0;
   out_4389506787646319273[272] = 0;
   out_4389506787646319273[273] = 0;
   out_4389506787646319273[274] = 0;
   out_4389506787646319273[275] = 0;
   out_4389506787646319273[276] = 0;
   out_4389506787646319273[277] = 0;
   out_4389506787646319273[278] = 0;
   out_4389506787646319273[279] = 0;
   out_4389506787646319273[280] = 0;
   out_4389506787646319273[281] = 0;
   out_4389506787646319273[282] = 0;
   out_4389506787646319273[283] = 0;
   out_4389506787646319273[284] = 0;
   out_4389506787646319273[285] = 1;
   out_4389506787646319273[286] = 0;
   out_4389506787646319273[287] = 0;
   out_4389506787646319273[288] = 0;
   out_4389506787646319273[289] = 0;
   out_4389506787646319273[290] = 0;
   out_4389506787646319273[291] = 0;
   out_4389506787646319273[292] = 0;
   out_4389506787646319273[293] = 0;
   out_4389506787646319273[294] = 0;
   out_4389506787646319273[295] = 0;
   out_4389506787646319273[296] = 0;
   out_4389506787646319273[297] = 0;
   out_4389506787646319273[298] = 0;
   out_4389506787646319273[299] = 0;
   out_4389506787646319273[300] = 0;
   out_4389506787646319273[301] = 0;
   out_4389506787646319273[302] = 0;
   out_4389506787646319273[303] = 0;
   out_4389506787646319273[304] = 1;
   out_4389506787646319273[305] = 0;
   out_4389506787646319273[306] = 0;
   out_4389506787646319273[307] = 0;
   out_4389506787646319273[308] = 0;
   out_4389506787646319273[309] = 0;
   out_4389506787646319273[310] = 0;
   out_4389506787646319273[311] = 0;
   out_4389506787646319273[312] = 0;
   out_4389506787646319273[313] = 0;
   out_4389506787646319273[314] = 0;
   out_4389506787646319273[315] = 0;
   out_4389506787646319273[316] = 0;
   out_4389506787646319273[317] = 0;
   out_4389506787646319273[318] = 0;
   out_4389506787646319273[319] = 0;
   out_4389506787646319273[320] = 0;
   out_4389506787646319273[321] = 0;
   out_4389506787646319273[322] = 0;
   out_4389506787646319273[323] = 1;
}
void h_4(double *state, double *unused, double *out_7900229132957898368) {
   out_7900229132957898368[0] = state[6] + state[9];
   out_7900229132957898368[1] = state[7] + state[10];
   out_7900229132957898368[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_6194427986550311123) {
   out_6194427986550311123[0] = 0;
   out_6194427986550311123[1] = 0;
   out_6194427986550311123[2] = 0;
   out_6194427986550311123[3] = 0;
   out_6194427986550311123[4] = 0;
   out_6194427986550311123[5] = 0;
   out_6194427986550311123[6] = 1;
   out_6194427986550311123[7] = 0;
   out_6194427986550311123[8] = 0;
   out_6194427986550311123[9] = 1;
   out_6194427986550311123[10] = 0;
   out_6194427986550311123[11] = 0;
   out_6194427986550311123[12] = 0;
   out_6194427986550311123[13] = 0;
   out_6194427986550311123[14] = 0;
   out_6194427986550311123[15] = 0;
   out_6194427986550311123[16] = 0;
   out_6194427986550311123[17] = 0;
   out_6194427986550311123[18] = 0;
   out_6194427986550311123[19] = 0;
   out_6194427986550311123[20] = 0;
   out_6194427986550311123[21] = 0;
   out_6194427986550311123[22] = 0;
   out_6194427986550311123[23] = 0;
   out_6194427986550311123[24] = 0;
   out_6194427986550311123[25] = 1;
   out_6194427986550311123[26] = 0;
   out_6194427986550311123[27] = 0;
   out_6194427986550311123[28] = 1;
   out_6194427986550311123[29] = 0;
   out_6194427986550311123[30] = 0;
   out_6194427986550311123[31] = 0;
   out_6194427986550311123[32] = 0;
   out_6194427986550311123[33] = 0;
   out_6194427986550311123[34] = 0;
   out_6194427986550311123[35] = 0;
   out_6194427986550311123[36] = 0;
   out_6194427986550311123[37] = 0;
   out_6194427986550311123[38] = 0;
   out_6194427986550311123[39] = 0;
   out_6194427986550311123[40] = 0;
   out_6194427986550311123[41] = 0;
   out_6194427986550311123[42] = 0;
   out_6194427986550311123[43] = 0;
   out_6194427986550311123[44] = 1;
   out_6194427986550311123[45] = 0;
   out_6194427986550311123[46] = 0;
   out_6194427986550311123[47] = 1;
   out_6194427986550311123[48] = 0;
   out_6194427986550311123[49] = 0;
   out_6194427986550311123[50] = 0;
   out_6194427986550311123[51] = 0;
   out_6194427986550311123[52] = 0;
   out_6194427986550311123[53] = 0;
}
void h_10(double *state, double *unused, double *out_1501509748922754826) {
   out_1501509748922754826[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1501509748922754826[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1501509748922754826[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_405671699547996788) {
   out_405671699547996788[0] = 0;
   out_405671699547996788[1] = 9.8100000000000005*cos(state[1]);
   out_405671699547996788[2] = 0;
   out_405671699547996788[3] = 0;
   out_405671699547996788[4] = -state[8];
   out_405671699547996788[5] = state[7];
   out_405671699547996788[6] = 0;
   out_405671699547996788[7] = state[5];
   out_405671699547996788[8] = -state[4];
   out_405671699547996788[9] = 0;
   out_405671699547996788[10] = 0;
   out_405671699547996788[11] = 0;
   out_405671699547996788[12] = 1;
   out_405671699547996788[13] = 0;
   out_405671699547996788[14] = 0;
   out_405671699547996788[15] = 1;
   out_405671699547996788[16] = 0;
   out_405671699547996788[17] = 0;
   out_405671699547996788[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_405671699547996788[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_405671699547996788[20] = 0;
   out_405671699547996788[21] = state[8];
   out_405671699547996788[22] = 0;
   out_405671699547996788[23] = -state[6];
   out_405671699547996788[24] = -state[5];
   out_405671699547996788[25] = 0;
   out_405671699547996788[26] = state[3];
   out_405671699547996788[27] = 0;
   out_405671699547996788[28] = 0;
   out_405671699547996788[29] = 0;
   out_405671699547996788[30] = 0;
   out_405671699547996788[31] = 1;
   out_405671699547996788[32] = 0;
   out_405671699547996788[33] = 0;
   out_405671699547996788[34] = 1;
   out_405671699547996788[35] = 0;
   out_405671699547996788[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_405671699547996788[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_405671699547996788[38] = 0;
   out_405671699547996788[39] = -state[7];
   out_405671699547996788[40] = state[6];
   out_405671699547996788[41] = 0;
   out_405671699547996788[42] = state[4];
   out_405671699547996788[43] = -state[3];
   out_405671699547996788[44] = 0;
   out_405671699547996788[45] = 0;
   out_405671699547996788[46] = 0;
   out_405671699547996788[47] = 0;
   out_405671699547996788[48] = 0;
   out_405671699547996788[49] = 0;
   out_405671699547996788[50] = 1;
   out_405671699547996788[51] = 0;
   out_405671699547996788[52] = 0;
   out_405671699547996788[53] = 1;
}
void h_13(double *state, double *unused, double *out_7045643975100234741) {
   out_7045643975100234741[0] = state[3];
   out_7045643975100234741[1] = state[4];
   out_7045643975100234741[2] = state[5];
}
void H_13(double *state, double *unused, double *out_8418560623856716469) {
   out_8418560623856716469[0] = 0;
   out_8418560623856716469[1] = 0;
   out_8418560623856716469[2] = 0;
   out_8418560623856716469[3] = 1;
   out_8418560623856716469[4] = 0;
   out_8418560623856716469[5] = 0;
   out_8418560623856716469[6] = 0;
   out_8418560623856716469[7] = 0;
   out_8418560623856716469[8] = 0;
   out_8418560623856716469[9] = 0;
   out_8418560623856716469[10] = 0;
   out_8418560623856716469[11] = 0;
   out_8418560623856716469[12] = 0;
   out_8418560623856716469[13] = 0;
   out_8418560623856716469[14] = 0;
   out_8418560623856716469[15] = 0;
   out_8418560623856716469[16] = 0;
   out_8418560623856716469[17] = 0;
   out_8418560623856716469[18] = 0;
   out_8418560623856716469[19] = 0;
   out_8418560623856716469[20] = 0;
   out_8418560623856716469[21] = 0;
   out_8418560623856716469[22] = 1;
   out_8418560623856716469[23] = 0;
   out_8418560623856716469[24] = 0;
   out_8418560623856716469[25] = 0;
   out_8418560623856716469[26] = 0;
   out_8418560623856716469[27] = 0;
   out_8418560623856716469[28] = 0;
   out_8418560623856716469[29] = 0;
   out_8418560623856716469[30] = 0;
   out_8418560623856716469[31] = 0;
   out_8418560623856716469[32] = 0;
   out_8418560623856716469[33] = 0;
   out_8418560623856716469[34] = 0;
   out_8418560623856716469[35] = 0;
   out_8418560623856716469[36] = 0;
   out_8418560623856716469[37] = 0;
   out_8418560623856716469[38] = 0;
   out_8418560623856716469[39] = 0;
   out_8418560623856716469[40] = 0;
   out_8418560623856716469[41] = 1;
   out_8418560623856716469[42] = 0;
   out_8418560623856716469[43] = 0;
   out_8418560623856716469[44] = 0;
   out_8418560623856716469[45] = 0;
   out_8418560623856716469[46] = 0;
   out_8418560623856716469[47] = 0;
   out_8418560623856716469[48] = 0;
   out_8418560623856716469[49] = 0;
   out_8418560623856716469[50] = 0;
   out_8418560623856716469[51] = 0;
   out_8418560623856716469[52] = 0;
   out_8418560623856716469[53] = 0;
}
void h_14(double *state, double *unused, double *out_9168456042374868013) {
   out_9168456042374868013[0] = state[6];
   out_9168456042374868013[1] = state[7];
   out_9168456042374868013[2] = state[8];
}
void H_14(double *state, double *unused, double *out_9169527654863868197) {
   out_9169527654863868197[0] = 0;
   out_9169527654863868197[1] = 0;
   out_9169527654863868197[2] = 0;
   out_9169527654863868197[3] = 0;
   out_9169527654863868197[4] = 0;
   out_9169527654863868197[5] = 0;
   out_9169527654863868197[6] = 1;
   out_9169527654863868197[7] = 0;
   out_9169527654863868197[8] = 0;
   out_9169527654863868197[9] = 0;
   out_9169527654863868197[10] = 0;
   out_9169527654863868197[11] = 0;
   out_9169527654863868197[12] = 0;
   out_9169527654863868197[13] = 0;
   out_9169527654863868197[14] = 0;
   out_9169527654863868197[15] = 0;
   out_9169527654863868197[16] = 0;
   out_9169527654863868197[17] = 0;
   out_9169527654863868197[18] = 0;
   out_9169527654863868197[19] = 0;
   out_9169527654863868197[20] = 0;
   out_9169527654863868197[21] = 0;
   out_9169527654863868197[22] = 0;
   out_9169527654863868197[23] = 0;
   out_9169527654863868197[24] = 0;
   out_9169527654863868197[25] = 1;
   out_9169527654863868197[26] = 0;
   out_9169527654863868197[27] = 0;
   out_9169527654863868197[28] = 0;
   out_9169527654863868197[29] = 0;
   out_9169527654863868197[30] = 0;
   out_9169527654863868197[31] = 0;
   out_9169527654863868197[32] = 0;
   out_9169527654863868197[33] = 0;
   out_9169527654863868197[34] = 0;
   out_9169527654863868197[35] = 0;
   out_9169527654863868197[36] = 0;
   out_9169527654863868197[37] = 0;
   out_9169527654863868197[38] = 0;
   out_9169527654863868197[39] = 0;
   out_9169527654863868197[40] = 0;
   out_9169527654863868197[41] = 0;
   out_9169527654863868197[42] = 0;
   out_9169527654863868197[43] = 0;
   out_9169527654863868197[44] = 1;
   out_9169527654863868197[45] = 0;
   out_9169527654863868197[46] = 0;
   out_9169527654863868197[47] = 0;
   out_9169527654863868197[48] = 0;
   out_9169527654863868197[49] = 0;
   out_9169527654863868197[50] = 0;
   out_9169527654863868197[51] = 0;
   out_9169527654863868197[52] = 0;
   out_9169527654863868197[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_4609995699708209030) {
  err_fun(nom_x, delta_x, out_4609995699708209030);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_846498770961814857) {
  inv_err_fun(nom_x, true_x, out_846498770961814857);
}
void pose_H_mod_fun(double *state, double *out_8480508877315332921) {
  H_mod_fun(state, out_8480508877315332921);
}
void pose_f_fun(double *state, double dt, double *out_3924421773068758435) {
  f_fun(state,  dt, out_3924421773068758435);
}
void pose_F_fun(double *state, double dt, double *out_4389506787646319273) {
  F_fun(state,  dt, out_4389506787646319273);
}
void pose_h_4(double *state, double *unused, double *out_7900229132957898368) {
  h_4(state, unused, out_7900229132957898368);
}
void pose_H_4(double *state, double *unused, double *out_6194427986550311123) {
  H_4(state, unused, out_6194427986550311123);
}
void pose_h_10(double *state, double *unused, double *out_1501509748922754826) {
  h_10(state, unused, out_1501509748922754826);
}
void pose_H_10(double *state, double *unused, double *out_405671699547996788) {
  H_10(state, unused, out_405671699547996788);
}
void pose_h_13(double *state, double *unused, double *out_7045643975100234741) {
  h_13(state, unused, out_7045643975100234741);
}
void pose_H_13(double *state, double *unused, double *out_8418560623856716469) {
  H_13(state, unused, out_8418560623856716469);
}
void pose_h_14(double *state, double *unused, double *out_9168456042374868013) {
  h_14(state, unused, out_9168456042374868013);
}
void pose_H_14(double *state, double *unused, double *out_9169527654863868197) {
  H_14(state, unused, out_9169527654863868197);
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
