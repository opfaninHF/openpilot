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
void err_fun(double *nom_x, double *delta_x, double *out_4475912011732331018) {
   out_4475912011732331018[0] = delta_x[0] + nom_x[0];
   out_4475912011732331018[1] = delta_x[1] + nom_x[1];
   out_4475912011732331018[2] = delta_x[2] + nom_x[2];
   out_4475912011732331018[3] = delta_x[3] + nom_x[3];
   out_4475912011732331018[4] = delta_x[4] + nom_x[4];
   out_4475912011732331018[5] = delta_x[5] + nom_x[5];
   out_4475912011732331018[6] = delta_x[6] + nom_x[6];
   out_4475912011732331018[7] = delta_x[7] + nom_x[7];
   out_4475912011732331018[8] = delta_x[8] + nom_x[8];
   out_4475912011732331018[9] = delta_x[9] + nom_x[9];
   out_4475912011732331018[10] = delta_x[10] + nom_x[10];
   out_4475912011732331018[11] = delta_x[11] + nom_x[11];
   out_4475912011732331018[12] = delta_x[12] + nom_x[12];
   out_4475912011732331018[13] = delta_x[13] + nom_x[13];
   out_4475912011732331018[14] = delta_x[14] + nom_x[14];
   out_4475912011732331018[15] = delta_x[15] + nom_x[15];
   out_4475912011732331018[16] = delta_x[16] + nom_x[16];
   out_4475912011732331018[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_7022916006218880006) {
   out_7022916006218880006[0] = -nom_x[0] + true_x[0];
   out_7022916006218880006[1] = -nom_x[1] + true_x[1];
   out_7022916006218880006[2] = -nom_x[2] + true_x[2];
   out_7022916006218880006[3] = -nom_x[3] + true_x[3];
   out_7022916006218880006[4] = -nom_x[4] + true_x[4];
   out_7022916006218880006[5] = -nom_x[5] + true_x[5];
   out_7022916006218880006[6] = -nom_x[6] + true_x[6];
   out_7022916006218880006[7] = -nom_x[7] + true_x[7];
   out_7022916006218880006[8] = -nom_x[8] + true_x[8];
   out_7022916006218880006[9] = -nom_x[9] + true_x[9];
   out_7022916006218880006[10] = -nom_x[10] + true_x[10];
   out_7022916006218880006[11] = -nom_x[11] + true_x[11];
   out_7022916006218880006[12] = -nom_x[12] + true_x[12];
   out_7022916006218880006[13] = -nom_x[13] + true_x[13];
   out_7022916006218880006[14] = -nom_x[14] + true_x[14];
   out_7022916006218880006[15] = -nom_x[15] + true_x[15];
   out_7022916006218880006[16] = -nom_x[16] + true_x[16];
   out_7022916006218880006[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_6887889948019441683) {
   out_6887889948019441683[0] = 1.0;
   out_6887889948019441683[1] = 0.0;
   out_6887889948019441683[2] = 0.0;
   out_6887889948019441683[3] = 0.0;
   out_6887889948019441683[4] = 0.0;
   out_6887889948019441683[5] = 0.0;
   out_6887889948019441683[6] = 0.0;
   out_6887889948019441683[7] = 0.0;
   out_6887889948019441683[8] = 0.0;
   out_6887889948019441683[9] = 0.0;
   out_6887889948019441683[10] = 0.0;
   out_6887889948019441683[11] = 0.0;
   out_6887889948019441683[12] = 0.0;
   out_6887889948019441683[13] = 0.0;
   out_6887889948019441683[14] = 0.0;
   out_6887889948019441683[15] = 0.0;
   out_6887889948019441683[16] = 0.0;
   out_6887889948019441683[17] = 0.0;
   out_6887889948019441683[18] = 0.0;
   out_6887889948019441683[19] = 1.0;
   out_6887889948019441683[20] = 0.0;
   out_6887889948019441683[21] = 0.0;
   out_6887889948019441683[22] = 0.0;
   out_6887889948019441683[23] = 0.0;
   out_6887889948019441683[24] = 0.0;
   out_6887889948019441683[25] = 0.0;
   out_6887889948019441683[26] = 0.0;
   out_6887889948019441683[27] = 0.0;
   out_6887889948019441683[28] = 0.0;
   out_6887889948019441683[29] = 0.0;
   out_6887889948019441683[30] = 0.0;
   out_6887889948019441683[31] = 0.0;
   out_6887889948019441683[32] = 0.0;
   out_6887889948019441683[33] = 0.0;
   out_6887889948019441683[34] = 0.0;
   out_6887889948019441683[35] = 0.0;
   out_6887889948019441683[36] = 0.0;
   out_6887889948019441683[37] = 0.0;
   out_6887889948019441683[38] = 1.0;
   out_6887889948019441683[39] = 0.0;
   out_6887889948019441683[40] = 0.0;
   out_6887889948019441683[41] = 0.0;
   out_6887889948019441683[42] = 0.0;
   out_6887889948019441683[43] = 0.0;
   out_6887889948019441683[44] = 0.0;
   out_6887889948019441683[45] = 0.0;
   out_6887889948019441683[46] = 0.0;
   out_6887889948019441683[47] = 0.0;
   out_6887889948019441683[48] = 0.0;
   out_6887889948019441683[49] = 0.0;
   out_6887889948019441683[50] = 0.0;
   out_6887889948019441683[51] = 0.0;
   out_6887889948019441683[52] = 0.0;
   out_6887889948019441683[53] = 0.0;
   out_6887889948019441683[54] = 0.0;
   out_6887889948019441683[55] = 0.0;
   out_6887889948019441683[56] = 0.0;
   out_6887889948019441683[57] = 1.0;
   out_6887889948019441683[58] = 0.0;
   out_6887889948019441683[59] = 0.0;
   out_6887889948019441683[60] = 0.0;
   out_6887889948019441683[61] = 0.0;
   out_6887889948019441683[62] = 0.0;
   out_6887889948019441683[63] = 0.0;
   out_6887889948019441683[64] = 0.0;
   out_6887889948019441683[65] = 0.0;
   out_6887889948019441683[66] = 0.0;
   out_6887889948019441683[67] = 0.0;
   out_6887889948019441683[68] = 0.0;
   out_6887889948019441683[69] = 0.0;
   out_6887889948019441683[70] = 0.0;
   out_6887889948019441683[71] = 0.0;
   out_6887889948019441683[72] = 0.0;
   out_6887889948019441683[73] = 0.0;
   out_6887889948019441683[74] = 0.0;
   out_6887889948019441683[75] = 0.0;
   out_6887889948019441683[76] = 1.0;
   out_6887889948019441683[77] = 0.0;
   out_6887889948019441683[78] = 0.0;
   out_6887889948019441683[79] = 0.0;
   out_6887889948019441683[80] = 0.0;
   out_6887889948019441683[81] = 0.0;
   out_6887889948019441683[82] = 0.0;
   out_6887889948019441683[83] = 0.0;
   out_6887889948019441683[84] = 0.0;
   out_6887889948019441683[85] = 0.0;
   out_6887889948019441683[86] = 0.0;
   out_6887889948019441683[87] = 0.0;
   out_6887889948019441683[88] = 0.0;
   out_6887889948019441683[89] = 0.0;
   out_6887889948019441683[90] = 0.0;
   out_6887889948019441683[91] = 0.0;
   out_6887889948019441683[92] = 0.0;
   out_6887889948019441683[93] = 0.0;
   out_6887889948019441683[94] = 0.0;
   out_6887889948019441683[95] = 1.0;
   out_6887889948019441683[96] = 0.0;
   out_6887889948019441683[97] = 0.0;
   out_6887889948019441683[98] = 0.0;
   out_6887889948019441683[99] = 0.0;
   out_6887889948019441683[100] = 0.0;
   out_6887889948019441683[101] = 0.0;
   out_6887889948019441683[102] = 0.0;
   out_6887889948019441683[103] = 0.0;
   out_6887889948019441683[104] = 0.0;
   out_6887889948019441683[105] = 0.0;
   out_6887889948019441683[106] = 0.0;
   out_6887889948019441683[107] = 0.0;
   out_6887889948019441683[108] = 0.0;
   out_6887889948019441683[109] = 0.0;
   out_6887889948019441683[110] = 0.0;
   out_6887889948019441683[111] = 0.0;
   out_6887889948019441683[112] = 0.0;
   out_6887889948019441683[113] = 0.0;
   out_6887889948019441683[114] = 1.0;
   out_6887889948019441683[115] = 0.0;
   out_6887889948019441683[116] = 0.0;
   out_6887889948019441683[117] = 0.0;
   out_6887889948019441683[118] = 0.0;
   out_6887889948019441683[119] = 0.0;
   out_6887889948019441683[120] = 0.0;
   out_6887889948019441683[121] = 0.0;
   out_6887889948019441683[122] = 0.0;
   out_6887889948019441683[123] = 0.0;
   out_6887889948019441683[124] = 0.0;
   out_6887889948019441683[125] = 0.0;
   out_6887889948019441683[126] = 0.0;
   out_6887889948019441683[127] = 0.0;
   out_6887889948019441683[128] = 0.0;
   out_6887889948019441683[129] = 0.0;
   out_6887889948019441683[130] = 0.0;
   out_6887889948019441683[131] = 0.0;
   out_6887889948019441683[132] = 0.0;
   out_6887889948019441683[133] = 1.0;
   out_6887889948019441683[134] = 0.0;
   out_6887889948019441683[135] = 0.0;
   out_6887889948019441683[136] = 0.0;
   out_6887889948019441683[137] = 0.0;
   out_6887889948019441683[138] = 0.0;
   out_6887889948019441683[139] = 0.0;
   out_6887889948019441683[140] = 0.0;
   out_6887889948019441683[141] = 0.0;
   out_6887889948019441683[142] = 0.0;
   out_6887889948019441683[143] = 0.0;
   out_6887889948019441683[144] = 0.0;
   out_6887889948019441683[145] = 0.0;
   out_6887889948019441683[146] = 0.0;
   out_6887889948019441683[147] = 0.0;
   out_6887889948019441683[148] = 0.0;
   out_6887889948019441683[149] = 0.0;
   out_6887889948019441683[150] = 0.0;
   out_6887889948019441683[151] = 0.0;
   out_6887889948019441683[152] = 1.0;
   out_6887889948019441683[153] = 0.0;
   out_6887889948019441683[154] = 0.0;
   out_6887889948019441683[155] = 0.0;
   out_6887889948019441683[156] = 0.0;
   out_6887889948019441683[157] = 0.0;
   out_6887889948019441683[158] = 0.0;
   out_6887889948019441683[159] = 0.0;
   out_6887889948019441683[160] = 0.0;
   out_6887889948019441683[161] = 0.0;
   out_6887889948019441683[162] = 0.0;
   out_6887889948019441683[163] = 0.0;
   out_6887889948019441683[164] = 0.0;
   out_6887889948019441683[165] = 0.0;
   out_6887889948019441683[166] = 0.0;
   out_6887889948019441683[167] = 0.0;
   out_6887889948019441683[168] = 0.0;
   out_6887889948019441683[169] = 0.0;
   out_6887889948019441683[170] = 0.0;
   out_6887889948019441683[171] = 1.0;
   out_6887889948019441683[172] = 0.0;
   out_6887889948019441683[173] = 0.0;
   out_6887889948019441683[174] = 0.0;
   out_6887889948019441683[175] = 0.0;
   out_6887889948019441683[176] = 0.0;
   out_6887889948019441683[177] = 0.0;
   out_6887889948019441683[178] = 0.0;
   out_6887889948019441683[179] = 0.0;
   out_6887889948019441683[180] = 0.0;
   out_6887889948019441683[181] = 0.0;
   out_6887889948019441683[182] = 0.0;
   out_6887889948019441683[183] = 0.0;
   out_6887889948019441683[184] = 0.0;
   out_6887889948019441683[185] = 0.0;
   out_6887889948019441683[186] = 0.0;
   out_6887889948019441683[187] = 0.0;
   out_6887889948019441683[188] = 0.0;
   out_6887889948019441683[189] = 0.0;
   out_6887889948019441683[190] = 1.0;
   out_6887889948019441683[191] = 0.0;
   out_6887889948019441683[192] = 0.0;
   out_6887889948019441683[193] = 0.0;
   out_6887889948019441683[194] = 0.0;
   out_6887889948019441683[195] = 0.0;
   out_6887889948019441683[196] = 0.0;
   out_6887889948019441683[197] = 0.0;
   out_6887889948019441683[198] = 0.0;
   out_6887889948019441683[199] = 0.0;
   out_6887889948019441683[200] = 0.0;
   out_6887889948019441683[201] = 0.0;
   out_6887889948019441683[202] = 0.0;
   out_6887889948019441683[203] = 0.0;
   out_6887889948019441683[204] = 0.0;
   out_6887889948019441683[205] = 0.0;
   out_6887889948019441683[206] = 0.0;
   out_6887889948019441683[207] = 0.0;
   out_6887889948019441683[208] = 0.0;
   out_6887889948019441683[209] = 1.0;
   out_6887889948019441683[210] = 0.0;
   out_6887889948019441683[211] = 0.0;
   out_6887889948019441683[212] = 0.0;
   out_6887889948019441683[213] = 0.0;
   out_6887889948019441683[214] = 0.0;
   out_6887889948019441683[215] = 0.0;
   out_6887889948019441683[216] = 0.0;
   out_6887889948019441683[217] = 0.0;
   out_6887889948019441683[218] = 0.0;
   out_6887889948019441683[219] = 0.0;
   out_6887889948019441683[220] = 0.0;
   out_6887889948019441683[221] = 0.0;
   out_6887889948019441683[222] = 0.0;
   out_6887889948019441683[223] = 0.0;
   out_6887889948019441683[224] = 0.0;
   out_6887889948019441683[225] = 0.0;
   out_6887889948019441683[226] = 0.0;
   out_6887889948019441683[227] = 0.0;
   out_6887889948019441683[228] = 1.0;
   out_6887889948019441683[229] = 0.0;
   out_6887889948019441683[230] = 0.0;
   out_6887889948019441683[231] = 0.0;
   out_6887889948019441683[232] = 0.0;
   out_6887889948019441683[233] = 0.0;
   out_6887889948019441683[234] = 0.0;
   out_6887889948019441683[235] = 0.0;
   out_6887889948019441683[236] = 0.0;
   out_6887889948019441683[237] = 0.0;
   out_6887889948019441683[238] = 0.0;
   out_6887889948019441683[239] = 0.0;
   out_6887889948019441683[240] = 0.0;
   out_6887889948019441683[241] = 0.0;
   out_6887889948019441683[242] = 0.0;
   out_6887889948019441683[243] = 0.0;
   out_6887889948019441683[244] = 0.0;
   out_6887889948019441683[245] = 0.0;
   out_6887889948019441683[246] = 0.0;
   out_6887889948019441683[247] = 1.0;
   out_6887889948019441683[248] = 0.0;
   out_6887889948019441683[249] = 0.0;
   out_6887889948019441683[250] = 0.0;
   out_6887889948019441683[251] = 0.0;
   out_6887889948019441683[252] = 0.0;
   out_6887889948019441683[253] = 0.0;
   out_6887889948019441683[254] = 0.0;
   out_6887889948019441683[255] = 0.0;
   out_6887889948019441683[256] = 0.0;
   out_6887889948019441683[257] = 0.0;
   out_6887889948019441683[258] = 0.0;
   out_6887889948019441683[259] = 0.0;
   out_6887889948019441683[260] = 0.0;
   out_6887889948019441683[261] = 0.0;
   out_6887889948019441683[262] = 0.0;
   out_6887889948019441683[263] = 0.0;
   out_6887889948019441683[264] = 0.0;
   out_6887889948019441683[265] = 0.0;
   out_6887889948019441683[266] = 1.0;
   out_6887889948019441683[267] = 0.0;
   out_6887889948019441683[268] = 0.0;
   out_6887889948019441683[269] = 0.0;
   out_6887889948019441683[270] = 0.0;
   out_6887889948019441683[271] = 0.0;
   out_6887889948019441683[272] = 0.0;
   out_6887889948019441683[273] = 0.0;
   out_6887889948019441683[274] = 0.0;
   out_6887889948019441683[275] = 0.0;
   out_6887889948019441683[276] = 0.0;
   out_6887889948019441683[277] = 0.0;
   out_6887889948019441683[278] = 0.0;
   out_6887889948019441683[279] = 0.0;
   out_6887889948019441683[280] = 0.0;
   out_6887889948019441683[281] = 0.0;
   out_6887889948019441683[282] = 0.0;
   out_6887889948019441683[283] = 0.0;
   out_6887889948019441683[284] = 0.0;
   out_6887889948019441683[285] = 1.0;
   out_6887889948019441683[286] = 0.0;
   out_6887889948019441683[287] = 0.0;
   out_6887889948019441683[288] = 0.0;
   out_6887889948019441683[289] = 0.0;
   out_6887889948019441683[290] = 0.0;
   out_6887889948019441683[291] = 0.0;
   out_6887889948019441683[292] = 0.0;
   out_6887889948019441683[293] = 0.0;
   out_6887889948019441683[294] = 0.0;
   out_6887889948019441683[295] = 0.0;
   out_6887889948019441683[296] = 0.0;
   out_6887889948019441683[297] = 0.0;
   out_6887889948019441683[298] = 0.0;
   out_6887889948019441683[299] = 0.0;
   out_6887889948019441683[300] = 0.0;
   out_6887889948019441683[301] = 0.0;
   out_6887889948019441683[302] = 0.0;
   out_6887889948019441683[303] = 0.0;
   out_6887889948019441683[304] = 1.0;
   out_6887889948019441683[305] = 0.0;
   out_6887889948019441683[306] = 0.0;
   out_6887889948019441683[307] = 0.0;
   out_6887889948019441683[308] = 0.0;
   out_6887889948019441683[309] = 0.0;
   out_6887889948019441683[310] = 0.0;
   out_6887889948019441683[311] = 0.0;
   out_6887889948019441683[312] = 0.0;
   out_6887889948019441683[313] = 0.0;
   out_6887889948019441683[314] = 0.0;
   out_6887889948019441683[315] = 0.0;
   out_6887889948019441683[316] = 0.0;
   out_6887889948019441683[317] = 0.0;
   out_6887889948019441683[318] = 0.0;
   out_6887889948019441683[319] = 0.0;
   out_6887889948019441683[320] = 0.0;
   out_6887889948019441683[321] = 0.0;
   out_6887889948019441683[322] = 0.0;
   out_6887889948019441683[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1829356182149583894) {
   out_1829356182149583894[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1829356182149583894[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1829356182149583894[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1829356182149583894[3] = dt*state[12] + state[3];
   out_1829356182149583894[4] = dt*state[13] + state[4];
   out_1829356182149583894[5] = dt*state[14] + state[5];
   out_1829356182149583894[6] = state[6];
   out_1829356182149583894[7] = state[7];
   out_1829356182149583894[8] = state[8];
   out_1829356182149583894[9] = state[9];
   out_1829356182149583894[10] = state[10];
   out_1829356182149583894[11] = state[11];
   out_1829356182149583894[12] = state[12];
   out_1829356182149583894[13] = state[13];
   out_1829356182149583894[14] = state[14];
   out_1829356182149583894[15] = state[15];
   out_1829356182149583894[16] = state[16];
   out_1829356182149583894[17] = state[17];
}
void F_fun(double *state, double dt, double *out_8768946676205082287) {
   out_8768946676205082287[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8768946676205082287[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8768946676205082287[2] = 0;
   out_8768946676205082287[3] = 0;
   out_8768946676205082287[4] = 0;
   out_8768946676205082287[5] = 0;
   out_8768946676205082287[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8768946676205082287[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8768946676205082287[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8768946676205082287[9] = 0;
   out_8768946676205082287[10] = 0;
   out_8768946676205082287[11] = 0;
   out_8768946676205082287[12] = 0;
   out_8768946676205082287[13] = 0;
   out_8768946676205082287[14] = 0;
   out_8768946676205082287[15] = 0;
   out_8768946676205082287[16] = 0;
   out_8768946676205082287[17] = 0;
   out_8768946676205082287[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8768946676205082287[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8768946676205082287[20] = 0;
   out_8768946676205082287[21] = 0;
   out_8768946676205082287[22] = 0;
   out_8768946676205082287[23] = 0;
   out_8768946676205082287[24] = 0;
   out_8768946676205082287[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8768946676205082287[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8768946676205082287[27] = 0;
   out_8768946676205082287[28] = 0;
   out_8768946676205082287[29] = 0;
   out_8768946676205082287[30] = 0;
   out_8768946676205082287[31] = 0;
   out_8768946676205082287[32] = 0;
   out_8768946676205082287[33] = 0;
   out_8768946676205082287[34] = 0;
   out_8768946676205082287[35] = 0;
   out_8768946676205082287[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8768946676205082287[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8768946676205082287[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8768946676205082287[39] = 0;
   out_8768946676205082287[40] = 0;
   out_8768946676205082287[41] = 0;
   out_8768946676205082287[42] = 0;
   out_8768946676205082287[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8768946676205082287[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8768946676205082287[45] = 0;
   out_8768946676205082287[46] = 0;
   out_8768946676205082287[47] = 0;
   out_8768946676205082287[48] = 0;
   out_8768946676205082287[49] = 0;
   out_8768946676205082287[50] = 0;
   out_8768946676205082287[51] = 0;
   out_8768946676205082287[52] = 0;
   out_8768946676205082287[53] = 0;
   out_8768946676205082287[54] = 0;
   out_8768946676205082287[55] = 0;
   out_8768946676205082287[56] = 0;
   out_8768946676205082287[57] = 1;
   out_8768946676205082287[58] = 0;
   out_8768946676205082287[59] = 0;
   out_8768946676205082287[60] = 0;
   out_8768946676205082287[61] = 0;
   out_8768946676205082287[62] = 0;
   out_8768946676205082287[63] = 0;
   out_8768946676205082287[64] = 0;
   out_8768946676205082287[65] = 0;
   out_8768946676205082287[66] = dt;
   out_8768946676205082287[67] = 0;
   out_8768946676205082287[68] = 0;
   out_8768946676205082287[69] = 0;
   out_8768946676205082287[70] = 0;
   out_8768946676205082287[71] = 0;
   out_8768946676205082287[72] = 0;
   out_8768946676205082287[73] = 0;
   out_8768946676205082287[74] = 0;
   out_8768946676205082287[75] = 0;
   out_8768946676205082287[76] = 1;
   out_8768946676205082287[77] = 0;
   out_8768946676205082287[78] = 0;
   out_8768946676205082287[79] = 0;
   out_8768946676205082287[80] = 0;
   out_8768946676205082287[81] = 0;
   out_8768946676205082287[82] = 0;
   out_8768946676205082287[83] = 0;
   out_8768946676205082287[84] = 0;
   out_8768946676205082287[85] = dt;
   out_8768946676205082287[86] = 0;
   out_8768946676205082287[87] = 0;
   out_8768946676205082287[88] = 0;
   out_8768946676205082287[89] = 0;
   out_8768946676205082287[90] = 0;
   out_8768946676205082287[91] = 0;
   out_8768946676205082287[92] = 0;
   out_8768946676205082287[93] = 0;
   out_8768946676205082287[94] = 0;
   out_8768946676205082287[95] = 1;
   out_8768946676205082287[96] = 0;
   out_8768946676205082287[97] = 0;
   out_8768946676205082287[98] = 0;
   out_8768946676205082287[99] = 0;
   out_8768946676205082287[100] = 0;
   out_8768946676205082287[101] = 0;
   out_8768946676205082287[102] = 0;
   out_8768946676205082287[103] = 0;
   out_8768946676205082287[104] = dt;
   out_8768946676205082287[105] = 0;
   out_8768946676205082287[106] = 0;
   out_8768946676205082287[107] = 0;
   out_8768946676205082287[108] = 0;
   out_8768946676205082287[109] = 0;
   out_8768946676205082287[110] = 0;
   out_8768946676205082287[111] = 0;
   out_8768946676205082287[112] = 0;
   out_8768946676205082287[113] = 0;
   out_8768946676205082287[114] = 1;
   out_8768946676205082287[115] = 0;
   out_8768946676205082287[116] = 0;
   out_8768946676205082287[117] = 0;
   out_8768946676205082287[118] = 0;
   out_8768946676205082287[119] = 0;
   out_8768946676205082287[120] = 0;
   out_8768946676205082287[121] = 0;
   out_8768946676205082287[122] = 0;
   out_8768946676205082287[123] = 0;
   out_8768946676205082287[124] = 0;
   out_8768946676205082287[125] = 0;
   out_8768946676205082287[126] = 0;
   out_8768946676205082287[127] = 0;
   out_8768946676205082287[128] = 0;
   out_8768946676205082287[129] = 0;
   out_8768946676205082287[130] = 0;
   out_8768946676205082287[131] = 0;
   out_8768946676205082287[132] = 0;
   out_8768946676205082287[133] = 1;
   out_8768946676205082287[134] = 0;
   out_8768946676205082287[135] = 0;
   out_8768946676205082287[136] = 0;
   out_8768946676205082287[137] = 0;
   out_8768946676205082287[138] = 0;
   out_8768946676205082287[139] = 0;
   out_8768946676205082287[140] = 0;
   out_8768946676205082287[141] = 0;
   out_8768946676205082287[142] = 0;
   out_8768946676205082287[143] = 0;
   out_8768946676205082287[144] = 0;
   out_8768946676205082287[145] = 0;
   out_8768946676205082287[146] = 0;
   out_8768946676205082287[147] = 0;
   out_8768946676205082287[148] = 0;
   out_8768946676205082287[149] = 0;
   out_8768946676205082287[150] = 0;
   out_8768946676205082287[151] = 0;
   out_8768946676205082287[152] = 1;
   out_8768946676205082287[153] = 0;
   out_8768946676205082287[154] = 0;
   out_8768946676205082287[155] = 0;
   out_8768946676205082287[156] = 0;
   out_8768946676205082287[157] = 0;
   out_8768946676205082287[158] = 0;
   out_8768946676205082287[159] = 0;
   out_8768946676205082287[160] = 0;
   out_8768946676205082287[161] = 0;
   out_8768946676205082287[162] = 0;
   out_8768946676205082287[163] = 0;
   out_8768946676205082287[164] = 0;
   out_8768946676205082287[165] = 0;
   out_8768946676205082287[166] = 0;
   out_8768946676205082287[167] = 0;
   out_8768946676205082287[168] = 0;
   out_8768946676205082287[169] = 0;
   out_8768946676205082287[170] = 0;
   out_8768946676205082287[171] = 1;
   out_8768946676205082287[172] = 0;
   out_8768946676205082287[173] = 0;
   out_8768946676205082287[174] = 0;
   out_8768946676205082287[175] = 0;
   out_8768946676205082287[176] = 0;
   out_8768946676205082287[177] = 0;
   out_8768946676205082287[178] = 0;
   out_8768946676205082287[179] = 0;
   out_8768946676205082287[180] = 0;
   out_8768946676205082287[181] = 0;
   out_8768946676205082287[182] = 0;
   out_8768946676205082287[183] = 0;
   out_8768946676205082287[184] = 0;
   out_8768946676205082287[185] = 0;
   out_8768946676205082287[186] = 0;
   out_8768946676205082287[187] = 0;
   out_8768946676205082287[188] = 0;
   out_8768946676205082287[189] = 0;
   out_8768946676205082287[190] = 1;
   out_8768946676205082287[191] = 0;
   out_8768946676205082287[192] = 0;
   out_8768946676205082287[193] = 0;
   out_8768946676205082287[194] = 0;
   out_8768946676205082287[195] = 0;
   out_8768946676205082287[196] = 0;
   out_8768946676205082287[197] = 0;
   out_8768946676205082287[198] = 0;
   out_8768946676205082287[199] = 0;
   out_8768946676205082287[200] = 0;
   out_8768946676205082287[201] = 0;
   out_8768946676205082287[202] = 0;
   out_8768946676205082287[203] = 0;
   out_8768946676205082287[204] = 0;
   out_8768946676205082287[205] = 0;
   out_8768946676205082287[206] = 0;
   out_8768946676205082287[207] = 0;
   out_8768946676205082287[208] = 0;
   out_8768946676205082287[209] = 1;
   out_8768946676205082287[210] = 0;
   out_8768946676205082287[211] = 0;
   out_8768946676205082287[212] = 0;
   out_8768946676205082287[213] = 0;
   out_8768946676205082287[214] = 0;
   out_8768946676205082287[215] = 0;
   out_8768946676205082287[216] = 0;
   out_8768946676205082287[217] = 0;
   out_8768946676205082287[218] = 0;
   out_8768946676205082287[219] = 0;
   out_8768946676205082287[220] = 0;
   out_8768946676205082287[221] = 0;
   out_8768946676205082287[222] = 0;
   out_8768946676205082287[223] = 0;
   out_8768946676205082287[224] = 0;
   out_8768946676205082287[225] = 0;
   out_8768946676205082287[226] = 0;
   out_8768946676205082287[227] = 0;
   out_8768946676205082287[228] = 1;
   out_8768946676205082287[229] = 0;
   out_8768946676205082287[230] = 0;
   out_8768946676205082287[231] = 0;
   out_8768946676205082287[232] = 0;
   out_8768946676205082287[233] = 0;
   out_8768946676205082287[234] = 0;
   out_8768946676205082287[235] = 0;
   out_8768946676205082287[236] = 0;
   out_8768946676205082287[237] = 0;
   out_8768946676205082287[238] = 0;
   out_8768946676205082287[239] = 0;
   out_8768946676205082287[240] = 0;
   out_8768946676205082287[241] = 0;
   out_8768946676205082287[242] = 0;
   out_8768946676205082287[243] = 0;
   out_8768946676205082287[244] = 0;
   out_8768946676205082287[245] = 0;
   out_8768946676205082287[246] = 0;
   out_8768946676205082287[247] = 1;
   out_8768946676205082287[248] = 0;
   out_8768946676205082287[249] = 0;
   out_8768946676205082287[250] = 0;
   out_8768946676205082287[251] = 0;
   out_8768946676205082287[252] = 0;
   out_8768946676205082287[253] = 0;
   out_8768946676205082287[254] = 0;
   out_8768946676205082287[255] = 0;
   out_8768946676205082287[256] = 0;
   out_8768946676205082287[257] = 0;
   out_8768946676205082287[258] = 0;
   out_8768946676205082287[259] = 0;
   out_8768946676205082287[260] = 0;
   out_8768946676205082287[261] = 0;
   out_8768946676205082287[262] = 0;
   out_8768946676205082287[263] = 0;
   out_8768946676205082287[264] = 0;
   out_8768946676205082287[265] = 0;
   out_8768946676205082287[266] = 1;
   out_8768946676205082287[267] = 0;
   out_8768946676205082287[268] = 0;
   out_8768946676205082287[269] = 0;
   out_8768946676205082287[270] = 0;
   out_8768946676205082287[271] = 0;
   out_8768946676205082287[272] = 0;
   out_8768946676205082287[273] = 0;
   out_8768946676205082287[274] = 0;
   out_8768946676205082287[275] = 0;
   out_8768946676205082287[276] = 0;
   out_8768946676205082287[277] = 0;
   out_8768946676205082287[278] = 0;
   out_8768946676205082287[279] = 0;
   out_8768946676205082287[280] = 0;
   out_8768946676205082287[281] = 0;
   out_8768946676205082287[282] = 0;
   out_8768946676205082287[283] = 0;
   out_8768946676205082287[284] = 0;
   out_8768946676205082287[285] = 1;
   out_8768946676205082287[286] = 0;
   out_8768946676205082287[287] = 0;
   out_8768946676205082287[288] = 0;
   out_8768946676205082287[289] = 0;
   out_8768946676205082287[290] = 0;
   out_8768946676205082287[291] = 0;
   out_8768946676205082287[292] = 0;
   out_8768946676205082287[293] = 0;
   out_8768946676205082287[294] = 0;
   out_8768946676205082287[295] = 0;
   out_8768946676205082287[296] = 0;
   out_8768946676205082287[297] = 0;
   out_8768946676205082287[298] = 0;
   out_8768946676205082287[299] = 0;
   out_8768946676205082287[300] = 0;
   out_8768946676205082287[301] = 0;
   out_8768946676205082287[302] = 0;
   out_8768946676205082287[303] = 0;
   out_8768946676205082287[304] = 1;
   out_8768946676205082287[305] = 0;
   out_8768946676205082287[306] = 0;
   out_8768946676205082287[307] = 0;
   out_8768946676205082287[308] = 0;
   out_8768946676205082287[309] = 0;
   out_8768946676205082287[310] = 0;
   out_8768946676205082287[311] = 0;
   out_8768946676205082287[312] = 0;
   out_8768946676205082287[313] = 0;
   out_8768946676205082287[314] = 0;
   out_8768946676205082287[315] = 0;
   out_8768946676205082287[316] = 0;
   out_8768946676205082287[317] = 0;
   out_8768946676205082287[318] = 0;
   out_8768946676205082287[319] = 0;
   out_8768946676205082287[320] = 0;
   out_8768946676205082287[321] = 0;
   out_8768946676205082287[322] = 0;
   out_8768946676205082287[323] = 1;
}
void h_4(double *state, double *unused, double *out_867208266294669837) {
   out_867208266294669837[0] = state[6] + state[9];
   out_867208266294669837[1] = state[7] + state[10];
   out_867208266294669837[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_2273262911090125319) {
   out_2273262911090125319[0] = 0;
   out_2273262911090125319[1] = 0;
   out_2273262911090125319[2] = 0;
   out_2273262911090125319[3] = 0;
   out_2273262911090125319[4] = 0;
   out_2273262911090125319[5] = 0;
   out_2273262911090125319[6] = 1;
   out_2273262911090125319[7] = 0;
   out_2273262911090125319[8] = 0;
   out_2273262911090125319[9] = 1;
   out_2273262911090125319[10] = 0;
   out_2273262911090125319[11] = 0;
   out_2273262911090125319[12] = 0;
   out_2273262911090125319[13] = 0;
   out_2273262911090125319[14] = 0;
   out_2273262911090125319[15] = 0;
   out_2273262911090125319[16] = 0;
   out_2273262911090125319[17] = 0;
   out_2273262911090125319[18] = 0;
   out_2273262911090125319[19] = 0;
   out_2273262911090125319[20] = 0;
   out_2273262911090125319[21] = 0;
   out_2273262911090125319[22] = 0;
   out_2273262911090125319[23] = 0;
   out_2273262911090125319[24] = 0;
   out_2273262911090125319[25] = 1;
   out_2273262911090125319[26] = 0;
   out_2273262911090125319[27] = 0;
   out_2273262911090125319[28] = 1;
   out_2273262911090125319[29] = 0;
   out_2273262911090125319[30] = 0;
   out_2273262911090125319[31] = 0;
   out_2273262911090125319[32] = 0;
   out_2273262911090125319[33] = 0;
   out_2273262911090125319[34] = 0;
   out_2273262911090125319[35] = 0;
   out_2273262911090125319[36] = 0;
   out_2273262911090125319[37] = 0;
   out_2273262911090125319[38] = 0;
   out_2273262911090125319[39] = 0;
   out_2273262911090125319[40] = 0;
   out_2273262911090125319[41] = 0;
   out_2273262911090125319[42] = 0;
   out_2273262911090125319[43] = 0;
   out_2273262911090125319[44] = 1;
   out_2273262911090125319[45] = 0;
   out_2273262911090125319[46] = 0;
   out_2273262911090125319[47] = 1;
   out_2273262911090125319[48] = 0;
   out_2273262911090125319[49] = 0;
   out_2273262911090125319[50] = 0;
   out_2273262911090125319[51] = 0;
   out_2273262911090125319[52] = 0;
   out_2273262911090125319[53] = 0;
}
void h_10(double *state, double *unused, double *out_2793165276117471442) {
   out_2793165276117471442[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_2793165276117471442[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_2793165276117471442[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_7376075252114630934) {
   out_7376075252114630934[0] = 0;
   out_7376075252114630934[1] = 9.8100000000000005*cos(state[1]);
   out_7376075252114630934[2] = 0;
   out_7376075252114630934[3] = 0;
   out_7376075252114630934[4] = -state[8];
   out_7376075252114630934[5] = state[7];
   out_7376075252114630934[6] = 0;
   out_7376075252114630934[7] = state[5];
   out_7376075252114630934[8] = -state[4];
   out_7376075252114630934[9] = 0;
   out_7376075252114630934[10] = 0;
   out_7376075252114630934[11] = 0;
   out_7376075252114630934[12] = 1;
   out_7376075252114630934[13] = 0;
   out_7376075252114630934[14] = 0;
   out_7376075252114630934[15] = 1;
   out_7376075252114630934[16] = 0;
   out_7376075252114630934[17] = 0;
   out_7376075252114630934[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_7376075252114630934[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_7376075252114630934[20] = 0;
   out_7376075252114630934[21] = state[8];
   out_7376075252114630934[22] = 0;
   out_7376075252114630934[23] = -state[6];
   out_7376075252114630934[24] = -state[5];
   out_7376075252114630934[25] = 0;
   out_7376075252114630934[26] = state[3];
   out_7376075252114630934[27] = 0;
   out_7376075252114630934[28] = 0;
   out_7376075252114630934[29] = 0;
   out_7376075252114630934[30] = 0;
   out_7376075252114630934[31] = 1;
   out_7376075252114630934[32] = 0;
   out_7376075252114630934[33] = 0;
   out_7376075252114630934[34] = 1;
   out_7376075252114630934[35] = 0;
   out_7376075252114630934[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_7376075252114630934[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_7376075252114630934[38] = 0;
   out_7376075252114630934[39] = -state[7];
   out_7376075252114630934[40] = state[6];
   out_7376075252114630934[41] = 0;
   out_7376075252114630934[42] = state[4];
   out_7376075252114630934[43] = -state[3];
   out_7376075252114630934[44] = 0;
   out_7376075252114630934[45] = 0;
   out_7376075252114630934[46] = 0;
   out_7376075252114630934[47] = 0;
   out_7376075252114630934[48] = 0;
   out_7376075252114630934[49] = 0;
   out_7376075252114630934[50] = 1;
   out_7376075252114630934[51] = 0;
   out_7376075252114630934[52] = 0;
   out_7376075252114630934[53] = 1;
}
void h_13(double *state, double *unused, double *out_6788035262414467832) {
   out_6788035262414467832[0] = state[3];
   out_6788035262414467832[1] = state[4];
   out_6788035262414467832[2] = state[5];
}
void H_13(double *state, double *unused, double *out_939010914242207482) {
   out_939010914242207482[0] = 0;
   out_939010914242207482[1] = 0;
   out_939010914242207482[2] = 0;
   out_939010914242207482[3] = 1;
   out_939010914242207482[4] = 0;
   out_939010914242207482[5] = 0;
   out_939010914242207482[6] = 0;
   out_939010914242207482[7] = 0;
   out_939010914242207482[8] = 0;
   out_939010914242207482[9] = 0;
   out_939010914242207482[10] = 0;
   out_939010914242207482[11] = 0;
   out_939010914242207482[12] = 0;
   out_939010914242207482[13] = 0;
   out_939010914242207482[14] = 0;
   out_939010914242207482[15] = 0;
   out_939010914242207482[16] = 0;
   out_939010914242207482[17] = 0;
   out_939010914242207482[18] = 0;
   out_939010914242207482[19] = 0;
   out_939010914242207482[20] = 0;
   out_939010914242207482[21] = 0;
   out_939010914242207482[22] = 1;
   out_939010914242207482[23] = 0;
   out_939010914242207482[24] = 0;
   out_939010914242207482[25] = 0;
   out_939010914242207482[26] = 0;
   out_939010914242207482[27] = 0;
   out_939010914242207482[28] = 0;
   out_939010914242207482[29] = 0;
   out_939010914242207482[30] = 0;
   out_939010914242207482[31] = 0;
   out_939010914242207482[32] = 0;
   out_939010914242207482[33] = 0;
   out_939010914242207482[34] = 0;
   out_939010914242207482[35] = 0;
   out_939010914242207482[36] = 0;
   out_939010914242207482[37] = 0;
   out_939010914242207482[38] = 0;
   out_939010914242207482[39] = 0;
   out_939010914242207482[40] = 0;
   out_939010914242207482[41] = 1;
   out_939010914242207482[42] = 0;
   out_939010914242207482[43] = 0;
   out_939010914242207482[44] = 0;
   out_939010914242207482[45] = 0;
   out_939010914242207482[46] = 0;
   out_939010914242207482[47] = 0;
   out_939010914242207482[48] = 0;
   out_939010914242207482[49] = 0;
   out_939010914242207482[50] = 0;
   out_939010914242207482[51] = 0;
   out_939010914242207482[52] = 0;
   out_939010914242207482[53] = 0;
}
void h_14(double *state, double *unused, double *out_5600643327373963212) {
   out_5600643327373963212[0] = state[6];
   out_5600643327373963212[1] = state[7];
   out_5600643327373963212[2] = state[8];
}
void H_14(double *state, double *unused, double *out_1689977945249359210) {
   out_1689977945249359210[0] = 0;
   out_1689977945249359210[1] = 0;
   out_1689977945249359210[2] = 0;
   out_1689977945249359210[3] = 0;
   out_1689977945249359210[4] = 0;
   out_1689977945249359210[5] = 0;
   out_1689977945249359210[6] = 1;
   out_1689977945249359210[7] = 0;
   out_1689977945249359210[8] = 0;
   out_1689977945249359210[9] = 0;
   out_1689977945249359210[10] = 0;
   out_1689977945249359210[11] = 0;
   out_1689977945249359210[12] = 0;
   out_1689977945249359210[13] = 0;
   out_1689977945249359210[14] = 0;
   out_1689977945249359210[15] = 0;
   out_1689977945249359210[16] = 0;
   out_1689977945249359210[17] = 0;
   out_1689977945249359210[18] = 0;
   out_1689977945249359210[19] = 0;
   out_1689977945249359210[20] = 0;
   out_1689977945249359210[21] = 0;
   out_1689977945249359210[22] = 0;
   out_1689977945249359210[23] = 0;
   out_1689977945249359210[24] = 0;
   out_1689977945249359210[25] = 1;
   out_1689977945249359210[26] = 0;
   out_1689977945249359210[27] = 0;
   out_1689977945249359210[28] = 0;
   out_1689977945249359210[29] = 0;
   out_1689977945249359210[30] = 0;
   out_1689977945249359210[31] = 0;
   out_1689977945249359210[32] = 0;
   out_1689977945249359210[33] = 0;
   out_1689977945249359210[34] = 0;
   out_1689977945249359210[35] = 0;
   out_1689977945249359210[36] = 0;
   out_1689977945249359210[37] = 0;
   out_1689977945249359210[38] = 0;
   out_1689977945249359210[39] = 0;
   out_1689977945249359210[40] = 0;
   out_1689977945249359210[41] = 0;
   out_1689977945249359210[42] = 0;
   out_1689977945249359210[43] = 0;
   out_1689977945249359210[44] = 1;
   out_1689977945249359210[45] = 0;
   out_1689977945249359210[46] = 0;
   out_1689977945249359210[47] = 0;
   out_1689977945249359210[48] = 0;
   out_1689977945249359210[49] = 0;
   out_1689977945249359210[50] = 0;
   out_1689977945249359210[51] = 0;
   out_1689977945249359210[52] = 0;
   out_1689977945249359210[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_4475912011732331018) {
  err_fun(nom_x, delta_x, out_4475912011732331018);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_7022916006218880006) {
  inv_err_fun(nom_x, true_x, out_7022916006218880006);
}
void pose_H_mod_fun(double *state, double *out_6887889948019441683) {
  H_mod_fun(state, out_6887889948019441683);
}
void pose_f_fun(double *state, double dt, double *out_1829356182149583894) {
  f_fun(state,  dt, out_1829356182149583894);
}
void pose_F_fun(double *state, double dt, double *out_8768946676205082287) {
  F_fun(state,  dt, out_8768946676205082287);
}
void pose_h_4(double *state, double *unused, double *out_867208266294669837) {
  h_4(state, unused, out_867208266294669837);
}
void pose_H_4(double *state, double *unused, double *out_2273262911090125319) {
  H_4(state, unused, out_2273262911090125319);
}
void pose_h_10(double *state, double *unused, double *out_2793165276117471442) {
  h_10(state, unused, out_2793165276117471442);
}
void pose_H_10(double *state, double *unused, double *out_7376075252114630934) {
  H_10(state, unused, out_7376075252114630934);
}
void pose_h_13(double *state, double *unused, double *out_6788035262414467832) {
  h_13(state, unused, out_6788035262414467832);
}
void pose_H_13(double *state, double *unused, double *out_939010914242207482) {
  H_13(state, unused, out_939010914242207482);
}
void pose_h_14(double *state, double *unused, double *out_5600643327373963212) {
  h_14(state, unused, out_5600643327373963212);
}
void pose_H_14(double *state, double *unused, double *out_1689977945249359210) {
  H_14(state, unused, out_1689977945249359210);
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
