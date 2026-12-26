#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_4171565380324662365) {
   out_4171565380324662365[0] = delta_x[0] + nom_x[0];
   out_4171565380324662365[1] = delta_x[1] + nom_x[1];
   out_4171565380324662365[2] = delta_x[2] + nom_x[2];
   out_4171565380324662365[3] = delta_x[3] + nom_x[3];
   out_4171565380324662365[4] = delta_x[4] + nom_x[4];
   out_4171565380324662365[5] = delta_x[5] + nom_x[5];
   out_4171565380324662365[6] = delta_x[6] + nom_x[6];
   out_4171565380324662365[7] = delta_x[7] + nom_x[7];
   out_4171565380324662365[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_5177994282617803770) {
   out_5177994282617803770[0] = -nom_x[0] + true_x[0];
   out_5177994282617803770[1] = -nom_x[1] + true_x[1];
   out_5177994282617803770[2] = -nom_x[2] + true_x[2];
   out_5177994282617803770[3] = -nom_x[3] + true_x[3];
   out_5177994282617803770[4] = -nom_x[4] + true_x[4];
   out_5177994282617803770[5] = -nom_x[5] + true_x[5];
   out_5177994282617803770[6] = -nom_x[6] + true_x[6];
   out_5177994282617803770[7] = -nom_x[7] + true_x[7];
   out_5177994282617803770[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_3024361673476352035) {
   out_3024361673476352035[0] = 1.0;
   out_3024361673476352035[1] = 0.0;
   out_3024361673476352035[2] = 0.0;
   out_3024361673476352035[3] = 0.0;
   out_3024361673476352035[4] = 0.0;
   out_3024361673476352035[5] = 0.0;
   out_3024361673476352035[6] = 0.0;
   out_3024361673476352035[7] = 0.0;
   out_3024361673476352035[8] = 0.0;
   out_3024361673476352035[9] = 0.0;
   out_3024361673476352035[10] = 1.0;
   out_3024361673476352035[11] = 0.0;
   out_3024361673476352035[12] = 0.0;
   out_3024361673476352035[13] = 0.0;
   out_3024361673476352035[14] = 0.0;
   out_3024361673476352035[15] = 0.0;
   out_3024361673476352035[16] = 0.0;
   out_3024361673476352035[17] = 0.0;
   out_3024361673476352035[18] = 0.0;
   out_3024361673476352035[19] = 0.0;
   out_3024361673476352035[20] = 1.0;
   out_3024361673476352035[21] = 0.0;
   out_3024361673476352035[22] = 0.0;
   out_3024361673476352035[23] = 0.0;
   out_3024361673476352035[24] = 0.0;
   out_3024361673476352035[25] = 0.0;
   out_3024361673476352035[26] = 0.0;
   out_3024361673476352035[27] = 0.0;
   out_3024361673476352035[28] = 0.0;
   out_3024361673476352035[29] = 0.0;
   out_3024361673476352035[30] = 1.0;
   out_3024361673476352035[31] = 0.0;
   out_3024361673476352035[32] = 0.0;
   out_3024361673476352035[33] = 0.0;
   out_3024361673476352035[34] = 0.0;
   out_3024361673476352035[35] = 0.0;
   out_3024361673476352035[36] = 0.0;
   out_3024361673476352035[37] = 0.0;
   out_3024361673476352035[38] = 0.0;
   out_3024361673476352035[39] = 0.0;
   out_3024361673476352035[40] = 1.0;
   out_3024361673476352035[41] = 0.0;
   out_3024361673476352035[42] = 0.0;
   out_3024361673476352035[43] = 0.0;
   out_3024361673476352035[44] = 0.0;
   out_3024361673476352035[45] = 0.0;
   out_3024361673476352035[46] = 0.0;
   out_3024361673476352035[47] = 0.0;
   out_3024361673476352035[48] = 0.0;
   out_3024361673476352035[49] = 0.0;
   out_3024361673476352035[50] = 1.0;
   out_3024361673476352035[51] = 0.0;
   out_3024361673476352035[52] = 0.0;
   out_3024361673476352035[53] = 0.0;
   out_3024361673476352035[54] = 0.0;
   out_3024361673476352035[55] = 0.0;
   out_3024361673476352035[56] = 0.0;
   out_3024361673476352035[57] = 0.0;
   out_3024361673476352035[58] = 0.0;
   out_3024361673476352035[59] = 0.0;
   out_3024361673476352035[60] = 1.0;
   out_3024361673476352035[61] = 0.0;
   out_3024361673476352035[62] = 0.0;
   out_3024361673476352035[63] = 0.0;
   out_3024361673476352035[64] = 0.0;
   out_3024361673476352035[65] = 0.0;
   out_3024361673476352035[66] = 0.0;
   out_3024361673476352035[67] = 0.0;
   out_3024361673476352035[68] = 0.0;
   out_3024361673476352035[69] = 0.0;
   out_3024361673476352035[70] = 1.0;
   out_3024361673476352035[71] = 0.0;
   out_3024361673476352035[72] = 0.0;
   out_3024361673476352035[73] = 0.0;
   out_3024361673476352035[74] = 0.0;
   out_3024361673476352035[75] = 0.0;
   out_3024361673476352035[76] = 0.0;
   out_3024361673476352035[77] = 0.0;
   out_3024361673476352035[78] = 0.0;
   out_3024361673476352035[79] = 0.0;
   out_3024361673476352035[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_8629200961002540730) {
   out_8629200961002540730[0] = state[0];
   out_8629200961002540730[1] = state[1];
   out_8629200961002540730[2] = state[2];
   out_8629200961002540730[3] = state[3];
   out_8629200961002540730[4] = state[4];
   out_8629200961002540730[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_8629200961002540730[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_8629200961002540730[7] = state[7];
   out_8629200961002540730[8] = state[8];
}
void F_fun(double *state, double dt, double *out_3387656005091153337) {
   out_3387656005091153337[0] = 1;
   out_3387656005091153337[1] = 0;
   out_3387656005091153337[2] = 0;
   out_3387656005091153337[3] = 0;
   out_3387656005091153337[4] = 0;
   out_3387656005091153337[5] = 0;
   out_3387656005091153337[6] = 0;
   out_3387656005091153337[7] = 0;
   out_3387656005091153337[8] = 0;
   out_3387656005091153337[9] = 0;
   out_3387656005091153337[10] = 1;
   out_3387656005091153337[11] = 0;
   out_3387656005091153337[12] = 0;
   out_3387656005091153337[13] = 0;
   out_3387656005091153337[14] = 0;
   out_3387656005091153337[15] = 0;
   out_3387656005091153337[16] = 0;
   out_3387656005091153337[17] = 0;
   out_3387656005091153337[18] = 0;
   out_3387656005091153337[19] = 0;
   out_3387656005091153337[20] = 1;
   out_3387656005091153337[21] = 0;
   out_3387656005091153337[22] = 0;
   out_3387656005091153337[23] = 0;
   out_3387656005091153337[24] = 0;
   out_3387656005091153337[25] = 0;
   out_3387656005091153337[26] = 0;
   out_3387656005091153337[27] = 0;
   out_3387656005091153337[28] = 0;
   out_3387656005091153337[29] = 0;
   out_3387656005091153337[30] = 1;
   out_3387656005091153337[31] = 0;
   out_3387656005091153337[32] = 0;
   out_3387656005091153337[33] = 0;
   out_3387656005091153337[34] = 0;
   out_3387656005091153337[35] = 0;
   out_3387656005091153337[36] = 0;
   out_3387656005091153337[37] = 0;
   out_3387656005091153337[38] = 0;
   out_3387656005091153337[39] = 0;
   out_3387656005091153337[40] = 1;
   out_3387656005091153337[41] = 0;
   out_3387656005091153337[42] = 0;
   out_3387656005091153337[43] = 0;
   out_3387656005091153337[44] = 0;
   out_3387656005091153337[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_3387656005091153337[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_3387656005091153337[47] = -dt*stiffness_front*state[0]/state[1];
   out_3387656005091153337[48] = -dt*stiffness_front*state[0]/state[1];
   out_3387656005091153337[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_3387656005091153337[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_3387656005091153337[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_3387656005091153337[52] = dt*stiffness_front*state[0]/state[1];
   out_3387656005091153337[53] = -9.8100000000000005*dt;
   out_3387656005091153337[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_3387656005091153337[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_3387656005091153337[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_3387656005091153337[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_3387656005091153337[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_3387656005091153337[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_3387656005091153337[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_3387656005091153337[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_3387656005091153337[62] = 0;
   out_3387656005091153337[63] = 0;
   out_3387656005091153337[64] = 0;
   out_3387656005091153337[65] = 0;
   out_3387656005091153337[66] = 0;
   out_3387656005091153337[67] = 0;
   out_3387656005091153337[68] = 0;
   out_3387656005091153337[69] = 0;
   out_3387656005091153337[70] = 1;
   out_3387656005091153337[71] = 0;
   out_3387656005091153337[72] = 0;
   out_3387656005091153337[73] = 0;
   out_3387656005091153337[74] = 0;
   out_3387656005091153337[75] = 0;
   out_3387656005091153337[76] = 0;
   out_3387656005091153337[77] = 0;
   out_3387656005091153337[78] = 0;
   out_3387656005091153337[79] = 0;
   out_3387656005091153337[80] = 1;
}
void h_25(double *state, double *unused, double *out_2924047382507159070) {
   out_2924047382507159070[0] = state[6];
}
void H_25(double *state, double *unused, double *out_8925359440343169630) {
   out_8925359440343169630[0] = 0;
   out_8925359440343169630[1] = 0;
   out_8925359440343169630[2] = 0;
   out_8925359440343169630[3] = 0;
   out_8925359440343169630[4] = 0;
   out_8925359440343169630[5] = 0;
   out_8925359440343169630[6] = 1;
   out_8925359440343169630[7] = 0;
   out_8925359440343169630[8] = 0;
}
void h_24(double *state, double *unused, double *out_5269925067193950785) {
   out_5269925067193950785[0] = state[4];
   out_5269925067193950785[1] = state[5];
}
void H_24(double *state, double *unused, double *out_1674030622492359924) {
   out_1674030622492359924[0] = 0;
   out_1674030622492359924[1] = 0;
   out_1674030622492359924[2] = 0;
   out_1674030622492359924[3] = 0;
   out_1674030622492359924[4] = 1;
   out_1674030622492359924[5] = 0;
   out_1674030622492359924[6] = 0;
   out_1674030622492359924[7] = 0;
   out_1674030622492359924[8] = 0;
   out_1674030622492359924[9] = 0;
   out_1674030622492359924[10] = 0;
   out_1674030622492359924[11] = 0;
   out_1674030622492359924[12] = 0;
   out_1674030622492359924[13] = 0;
   out_1674030622492359924[14] = 1;
   out_1674030622492359924[15] = 0;
   out_1674030622492359924[16] = 0;
   out_1674030622492359924[17] = 0;
}
void h_30(double *state, double *unused, double *out_8169314971741193732) {
   out_8169314971741193732[0] = state[4];
}
void H_30(double *state, double *unused, double *out_4397663110215561432) {
   out_4397663110215561432[0] = 0;
   out_4397663110215561432[1] = 0;
   out_4397663110215561432[2] = 0;
   out_4397663110215561432[3] = 0;
   out_4397663110215561432[4] = 1;
   out_4397663110215561432[5] = 0;
   out_4397663110215561432[6] = 0;
   out_4397663110215561432[7] = 0;
   out_4397663110215561432[8] = 0;
}
void h_26(double *state, double *unused, double *out_5900735121148552550) {
   out_5900735121148552550[0] = state[7];
}
void H_26(double *state, double *unused, double *out_5183856121469113406) {
   out_5183856121469113406[0] = 0;
   out_5183856121469113406[1] = 0;
   out_5183856121469113406[2] = 0;
   out_5183856121469113406[3] = 0;
   out_5183856121469113406[4] = 0;
   out_5183856121469113406[5] = 0;
   out_5183856121469113406[6] = 0;
   out_5183856121469113406[7] = 1;
   out_5183856121469113406[8] = 0;
}
void h_27(double *state, double *unused, double *out_2077625885153686575) {
   out_2077625885153686575[0] = state[3];
}
void H_27(double *state, double *unused, double *out_2222899798415136521) {
   out_2222899798415136521[0] = 0;
   out_2222899798415136521[1] = 0;
   out_2222899798415136521[2] = 0;
   out_2222899798415136521[3] = 1;
   out_2222899798415136521[4] = 0;
   out_2222899798415136521[5] = 0;
   out_2222899798415136521[6] = 0;
   out_2222899798415136521[7] = 0;
   out_2222899798415136521[8] = 0;
}
void h_29(double *state, double *unused, double *out_3167641704080348087) {
   out_3167641704080348087[0] = state[1];
}
void H_29(double *state, double *unused, double *out_4907894454529953616) {
   out_4907894454529953616[0] = 0;
   out_4907894454529953616[1] = 1;
   out_4907894454529953616[2] = 0;
   out_4907894454529953616[3] = 0;
   out_4907894454529953616[4] = 0;
   out_4907894454529953616[5] = 0;
   out_4907894454529953616[6] = 0;
   out_4907894454529953616[7] = 0;
   out_4907894454529953616[8] = 0;
}
void h_28(double *state, double *unused, double *out_5357517549275014238) {
   out_5357517549275014238[0] = state[0];
}
void H_28(double *state, double *unused, double *out_174504562539576958) {
   out_174504562539576958[0] = 1;
   out_174504562539576958[1] = 0;
   out_174504562539576958[2] = 0;
   out_174504562539576958[3] = 0;
   out_174504562539576958[4] = 0;
   out_174504562539576958[5] = 0;
   out_174504562539576958[6] = 0;
   out_174504562539576958[7] = 0;
   out_174504562539576958[8] = 0;
}
void h_31(double *state, double *unused, double *out_3846787843843191866) {
   out_3846787843843191866[0] = state[8];
}
void H_31(double *state, double *unused, double *out_4557648019235761930) {
   out_4557648019235761930[0] = 0;
   out_4557648019235761930[1] = 0;
   out_4557648019235761930[2] = 0;
   out_4557648019235761930[3] = 0;
   out_4557648019235761930[4] = 0;
   out_4557648019235761930[5] = 0;
   out_4557648019235761930[6] = 0;
   out_4557648019235761930[7] = 0;
   out_4557648019235761930[8] = 1;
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

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_4171565380324662365) {
  err_fun(nom_x, delta_x, out_4171565380324662365);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_5177994282617803770) {
  inv_err_fun(nom_x, true_x, out_5177994282617803770);
}
void car_H_mod_fun(double *state, double *out_3024361673476352035) {
  H_mod_fun(state, out_3024361673476352035);
}
void car_f_fun(double *state, double dt, double *out_8629200961002540730) {
  f_fun(state,  dt, out_8629200961002540730);
}
void car_F_fun(double *state, double dt, double *out_3387656005091153337) {
  F_fun(state,  dt, out_3387656005091153337);
}
void car_h_25(double *state, double *unused, double *out_2924047382507159070) {
  h_25(state, unused, out_2924047382507159070);
}
void car_H_25(double *state, double *unused, double *out_8925359440343169630) {
  H_25(state, unused, out_8925359440343169630);
}
void car_h_24(double *state, double *unused, double *out_5269925067193950785) {
  h_24(state, unused, out_5269925067193950785);
}
void car_H_24(double *state, double *unused, double *out_1674030622492359924) {
  H_24(state, unused, out_1674030622492359924);
}
void car_h_30(double *state, double *unused, double *out_8169314971741193732) {
  h_30(state, unused, out_8169314971741193732);
}
void car_H_30(double *state, double *unused, double *out_4397663110215561432) {
  H_30(state, unused, out_4397663110215561432);
}
void car_h_26(double *state, double *unused, double *out_5900735121148552550) {
  h_26(state, unused, out_5900735121148552550);
}
void car_H_26(double *state, double *unused, double *out_5183856121469113406) {
  H_26(state, unused, out_5183856121469113406);
}
void car_h_27(double *state, double *unused, double *out_2077625885153686575) {
  h_27(state, unused, out_2077625885153686575);
}
void car_H_27(double *state, double *unused, double *out_2222899798415136521) {
  H_27(state, unused, out_2222899798415136521);
}
void car_h_29(double *state, double *unused, double *out_3167641704080348087) {
  h_29(state, unused, out_3167641704080348087);
}
void car_H_29(double *state, double *unused, double *out_4907894454529953616) {
  H_29(state, unused, out_4907894454529953616);
}
void car_h_28(double *state, double *unused, double *out_5357517549275014238) {
  h_28(state, unused, out_5357517549275014238);
}
void car_H_28(double *state, double *unused, double *out_174504562539576958) {
  H_28(state, unused, out_174504562539576958);
}
void car_h_31(double *state, double *unused, double *out_3846787843843191866) {
  h_31(state, unused, out_3846787843843191866);
}
void car_H_31(double *state, double *unused, double *out_4557648019235761930) {
  H_31(state, unused, out_4557648019235761930);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
