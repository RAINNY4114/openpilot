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
void err_fun(double *nom_x, double *delta_x, double *out_3213421817887331182) {
   out_3213421817887331182[0] = delta_x[0] + nom_x[0];
   out_3213421817887331182[1] = delta_x[1] + nom_x[1];
   out_3213421817887331182[2] = delta_x[2] + nom_x[2];
   out_3213421817887331182[3] = delta_x[3] + nom_x[3];
   out_3213421817887331182[4] = delta_x[4] + nom_x[4];
   out_3213421817887331182[5] = delta_x[5] + nom_x[5];
   out_3213421817887331182[6] = delta_x[6] + nom_x[6];
   out_3213421817887331182[7] = delta_x[7] + nom_x[7];
   out_3213421817887331182[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_2246742238826971845) {
   out_2246742238826971845[0] = -nom_x[0] + true_x[0];
   out_2246742238826971845[1] = -nom_x[1] + true_x[1];
   out_2246742238826971845[2] = -nom_x[2] + true_x[2];
   out_2246742238826971845[3] = -nom_x[3] + true_x[3];
   out_2246742238826971845[4] = -nom_x[4] + true_x[4];
   out_2246742238826971845[5] = -nom_x[5] + true_x[5];
   out_2246742238826971845[6] = -nom_x[6] + true_x[6];
   out_2246742238826971845[7] = -nom_x[7] + true_x[7];
   out_2246742238826971845[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_6848672162774912239) {
   out_6848672162774912239[0] = 1.0;
   out_6848672162774912239[1] = 0.0;
   out_6848672162774912239[2] = 0.0;
   out_6848672162774912239[3] = 0.0;
   out_6848672162774912239[4] = 0.0;
   out_6848672162774912239[5] = 0.0;
   out_6848672162774912239[6] = 0.0;
   out_6848672162774912239[7] = 0.0;
   out_6848672162774912239[8] = 0.0;
   out_6848672162774912239[9] = 0.0;
   out_6848672162774912239[10] = 1.0;
   out_6848672162774912239[11] = 0.0;
   out_6848672162774912239[12] = 0.0;
   out_6848672162774912239[13] = 0.0;
   out_6848672162774912239[14] = 0.0;
   out_6848672162774912239[15] = 0.0;
   out_6848672162774912239[16] = 0.0;
   out_6848672162774912239[17] = 0.0;
   out_6848672162774912239[18] = 0.0;
   out_6848672162774912239[19] = 0.0;
   out_6848672162774912239[20] = 1.0;
   out_6848672162774912239[21] = 0.0;
   out_6848672162774912239[22] = 0.0;
   out_6848672162774912239[23] = 0.0;
   out_6848672162774912239[24] = 0.0;
   out_6848672162774912239[25] = 0.0;
   out_6848672162774912239[26] = 0.0;
   out_6848672162774912239[27] = 0.0;
   out_6848672162774912239[28] = 0.0;
   out_6848672162774912239[29] = 0.0;
   out_6848672162774912239[30] = 1.0;
   out_6848672162774912239[31] = 0.0;
   out_6848672162774912239[32] = 0.0;
   out_6848672162774912239[33] = 0.0;
   out_6848672162774912239[34] = 0.0;
   out_6848672162774912239[35] = 0.0;
   out_6848672162774912239[36] = 0.0;
   out_6848672162774912239[37] = 0.0;
   out_6848672162774912239[38] = 0.0;
   out_6848672162774912239[39] = 0.0;
   out_6848672162774912239[40] = 1.0;
   out_6848672162774912239[41] = 0.0;
   out_6848672162774912239[42] = 0.0;
   out_6848672162774912239[43] = 0.0;
   out_6848672162774912239[44] = 0.0;
   out_6848672162774912239[45] = 0.0;
   out_6848672162774912239[46] = 0.0;
   out_6848672162774912239[47] = 0.0;
   out_6848672162774912239[48] = 0.0;
   out_6848672162774912239[49] = 0.0;
   out_6848672162774912239[50] = 1.0;
   out_6848672162774912239[51] = 0.0;
   out_6848672162774912239[52] = 0.0;
   out_6848672162774912239[53] = 0.0;
   out_6848672162774912239[54] = 0.0;
   out_6848672162774912239[55] = 0.0;
   out_6848672162774912239[56] = 0.0;
   out_6848672162774912239[57] = 0.0;
   out_6848672162774912239[58] = 0.0;
   out_6848672162774912239[59] = 0.0;
   out_6848672162774912239[60] = 1.0;
   out_6848672162774912239[61] = 0.0;
   out_6848672162774912239[62] = 0.0;
   out_6848672162774912239[63] = 0.0;
   out_6848672162774912239[64] = 0.0;
   out_6848672162774912239[65] = 0.0;
   out_6848672162774912239[66] = 0.0;
   out_6848672162774912239[67] = 0.0;
   out_6848672162774912239[68] = 0.0;
   out_6848672162774912239[69] = 0.0;
   out_6848672162774912239[70] = 1.0;
   out_6848672162774912239[71] = 0.0;
   out_6848672162774912239[72] = 0.0;
   out_6848672162774912239[73] = 0.0;
   out_6848672162774912239[74] = 0.0;
   out_6848672162774912239[75] = 0.0;
   out_6848672162774912239[76] = 0.0;
   out_6848672162774912239[77] = 0.0;
   out_6848672162774912239[78] = 0.0;
   out_6848672162774912239[79] = 0.0;
   out_6848672162774912239[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_4953780150229616369) {
   out_4953780150229616369[0] = state[0];
   out_4953780150229616369[1] = state[1];
   out_4953780150229616369[2] = state[2];
   out_4953780150229616369[3] = state[3];
   out_4953780150229616369[4] = state[4];
   out_4953780150229616369[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_4953780150229616369[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_4953780150229616369[7] = state[7];
   out_4953780150229616369[8] = state[8];
}
void F_fun(double *state, double dt, double *out_4920507852593505342) {
   out_4920507852593505342[0] = 1;
   out_4920507852593505342[1] = 0;
   out_4920507852593505342[2] = 0;
   out_4920507852593505342[3] = 0;
   out_4920507852593505342[4] = 0;
   out_4920507852593505342[5] = 0;
   out_4920507852593505342[6] = 0;
   out_4920507852593505342[7] = 0;
   out_4920507852593505342[8] = 0;
   out_4920507852593505342[9] = 0;
   out_4920507852593505342[10] = 1;
   out_4920507852593505342[11] = 0;
   out_4920507852593505342[12] = 0;
   out_4920507852593505342[13] = 0;
   out_4920507852593505342[14] = 0;
   out_4920507852593505342[15] = 0;
   out_4920507852593505342[16] = 0;
   out_4920507852593505342[17] = 0;
   out_4920507852593505342[18] = 0;
   out_4920507852593505342[19] = 0;
   out_4920507852593505342[20] = 1;
   out_4920507852593505342[21] = 0;
   out_4920507852593505342[22] = 0;
   out_4920507852593505342[23] = 0;
   out_4920507852593505342[24] = 0;
   out_4920507852593505342[25] = 0;
   out_4920507852593505342[26] = 0;
   out_4920507852593505342[27] = 0;
   out_4920507852593505342[28] = 0;
   out_4920507852593505342[29] = 0;
   out_4920507852593505342[30] = 1;
   out_4920507852593505342[31] = 0;
   out_4920507852593505342[32] = 0;
   out_4920507852593505342[33] = 0;
   out_4920507852593505342[34] = 0;
   out_4920507852593505342[35] = 0;
   out_4920507852593505342[36] = 0;
   out_4920507852593505342[37] = 0;
   out_4920507852593505342[38] = 0;
   out_4920507852593505342[39] = 0;
   out_4920507852593505342[40] = 1;
   out_4920507852593505342[41] = 0;
   out_4920507852593505342[42] = 0;
   out_4920507852593505342[43] = 0;
   out_4920507852593505342[44] = 0;
   out_4920507852593505342[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_4920507852593505342[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_4920507852593505342[47] = -dt*stiffness_front*state[0]/state[1];
   out_4920507852593505342[48] = -dt*stiffness_front*state[0]/state[1];
   out_4920507852593505342[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_4920507852593505342[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_4920507852593505342[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_4920507852593505342[52] = dt*stiffness_front*state[0]/state[1];
   out_4920507852593505342[53] = -9.8100000000000005*dt;
   out_4920507852593505342[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_4920507852593505342[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_4920507852593505342[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_4920507852593505342[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_4920507852593505342[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_4920507852593505342[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_4920507852593505342[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_4920507852593505342[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_4920507852593505342[62] = 0;
   out_4920507852593505342[63] = 0;
   out_4920507852593505342[64] = 0;
   out_4920507852593505342[65] = 0;
   out_4920507852593505342[66] = 0;
   out_4920507852593505342[67] = 0;
   out_4920507852593505342[68] = 0;
   out_4920507852593505342[69] = 0;
   out_4920507852593505342[70] = 1;
   out_4920507852593505342[71] = 0;
   out_4920507852593505342[72] = 0;
   out_4920507852593505342[73] = 0;
   out_4920507852593505342[74] = 0;
   out_4920507852593505342[75] = 0;
   out_4920507852593505342[76] = 0;
   out_4920507852593505342[77] = 0;
   out_4920507852593505342[78] = 0;
   out_4920507852593505342[79] = 0;
   out_4920507852593505342[80] = 1;
}
void h_25(double *state, double *unused, double *out_8509712357094281491) {
   out_8509712357094281491[0] = state[6];
}
void H_25(double *state, double *unused, double *out_7723980907113915219) {
   out_7723980907113915219[0] = 0;
   out_7723980907113915219[1] = 0;
   out_7723980907113915219[2] = 0;
   out_7723980907113915219[3] = 0;
   out_7723980907113915219[4] = 0;
   out_7723980907113915219[5] = 0;
   out_7723980907113915219[6] = 1;
   out_7723980907113915219[7] = 0;
   out_7723980907113915219[8] = 0;
}
void h_24(double *state, double *unused, double *out_1022023401439993258) {
   out_1022023401439993258[0] = state[4];
   out_1022023401439993258[1] = state[5];
}
void H_24(double *state, double *unused, double *out_7164837567793313261) {
   out_7164837567793313261[0] = 0;
   out_7164837567793313261[1] = 0;
   out_7164837567793313261[2] = 0;
   out_7164837567793313261[3] = 0;
   out_7164837567793313261[4] = 1;
   out_7164837567793313261[5] = 0;
   out_7164837567793313261[6] = 0;
   out_7164837567793313261[7] = 0;
   out_7164837567793313261[8] = 0;
   out_7164837567793313261[9] = 0;
   out_7164837567793313261[10] = 0;
   out_7164837567793313261[11] = 0;
   out_7164837567793313261[12] = 0;
   out_7164837567793313261[13] = 0;
   out_7164837567793313261[14] = 1;
   out_7164837567793313261[15] = 0;
   out_7164837567793313261[16] = 0;
   out_7164837567793313261[17] = 0;
}
void h_30(double *state, double *unused, double *out_9111130514707645045) {
   out_9111130514707645045[0] = state[4];
}
void H_30(double *state, double *unused, double *out_8204430208088387770) {
   out_8204430208088387770[0] = 0;
   out_8204430208088387770[1] = 0;
   out_8204430208088387770[2] = 0;
   out_8204430208088387770[3] = 0;
   out_8204430208088387770[4] = 1;
   out_8204430208088387770[5] = 0;
   out_8204430208088387770[6] = 0;
   out_8204430208088387770[7] = 0;
   out_8204430208088387770[8] = 0;
}
void h_26(double *state, double *unused, double *out_8508063726150949752) {
   out_8508063726150949752[0] = state[7];
}
void H_26(double *state, double *unused, double *out_3982477588239858995) {
   out_3982477588239858995[0] = 0;
   out_3982477588239858995[1] = 0;
   out_3982477588239858995[2] = 0;
   out_3982477588239858995[3] = 0;
   out_3982477588239858995[4] = 0;
   out_3982477588239858995[5] = 0;
   out_3982477588239858995[6] = 0;
   out_3982477588239858995[7] = 1;
   out_3982477588239858995[8] = 0;
}
void h_27(double *state, double *unused, double *out_3508039089433435846) {
   out_3508039089433435846[0] = state[3];
}
void H_27(double *state, double *unused, double *out_8067550553820738935) {
   out_8067550553820738935[0] = 0;
   out_8067550553820738935[1] = 0;
   out_8067550553820738935[2] = 0;
   out_8067550553820738935[3] = 1;
   out_8067550553820738935[4] = 0;
   out_8067550553820738935[5] = 0;
   out_8067550553820738935[6] = 0;
   out_8067550553820738935[7] = 0;
   out_8067550553820738935[8] = 0;
}
void h_29(double *state, double *unused, double *out_8167869757925764834) {
   out_8167869757925764834[0] = state[1];
}
void H_29(double *state, double *unused, double *out_7694198863773995586) {
   out_7694198863773995586[0] = 0;
   out_7694198863773995586[1] = 1;
   out_7694198863773995586[2] = 0;
   out_7694198863773995586[3] = 0;
   out_7694198863773995586[4] = 0;
   out_7694198863773995586[5] = 0;
   out_7694198863773995586[6] = 0;
   out_7694198863773995586[7] = 0;
   out_7694198863773995586[8] = 0;
}
void h_28(double *state, double *unused, double *out_5512504323007040596) {
   out_5512504323007040596[0] = state[0];
}
void H_28(double *state, double *unused, double *out_5670146192866025456) {
   out_5670146192866025456[0] = 1;
   out_5670146192866025456[1] = 0;
   out_5670146192866025456[2] = 0;
   out_5670146192866025456[3] = 0;
   out_5670146192866025456[4] = 0;
   out_5670146192866025456[5] = 0;
   out_5670146192866025456[6] = 0;
   out_5670146192866025456[7] = 0;
   out_5670146192866025456[8] = 0;
}
void h_31(double *state, double *unused, double *out_746447100273609050) {
   out_746447100273609050[0] = state[8];
}
void H_31(double *state, double *unused, double *out_3356269486006507519) {
   out_3356269486006507519[0] = 0;
   out_3356269486006507519[1] = 0;
   out_3356269486006507519[2] = 0;
   out_3356269486006507519[3] = 0;
   out_3356269486006507519[4] = 0;
   out_3356269486006507519[5] = 0;
   out_3356269486006507519[6] = 0;
   out_3356269486006507519[7] = 0;
   out_3356269486006507519[8] = 1;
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
void car_err_fun(double *nom_x, double *delta_x, double *out_3213421817887331182) {
  err_fun(nom_x, delta_x, out_3213421817887331182);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_2246742238826971845) {
  inv_err_fun(nom_x, true_x, out_2246742238826971845);
}
void car_H_mod_fun(double *state, double *out_6848672162774912239) {
  H_mod_fun(state, out_6848672162774912239);
}
void car_f_fun(double *state, double dt, double *out_4953780150229616369) {
  f_fun(state,  dt, out_4953780150229616369);
}
void car_F_fun(double *state, double dt, double *out_4920507852593505342) {
  F_fun(state,  dt, out_4920507852593505342);
}
void car_h_25(double *state, double *unused, double *out_8509712357094281491) {
  h_25(state, unused, out_8509712357094281491);
}
void car_H_25(double *state, double *unused, double *out_7723980907113915219) {
  H_25(state, unused, out_7723980907113915219);
}
void car_h_24(double *state, double *unused, double *out_1022023401439993258) {
  h_24(state, unused, out_1022023401439993258);
}
void car_H_24(double *state, double *unused, double *out_7164837567793313261) {
  H_24(state, unused, out_7164837567793313261);
}
void car_h_30(double *state, double *unused, double *out_9111130514707645045) {
  h_30(state, unused, out_9111130514707645045);
}
void car_H_30(double *state, double *unused, double *out_8204430208088387770) {
  H_30(state, unused, out_8204430208088387770);
}
void car_h_26(double *state, double *unused, double *out_8508063726150949752) {
  h_26(state, unused, out_8508063726150949752);
}
void car_H_26(double *state, double *unused, double *out_3982477588239858995) {
  H_26(state, unused, out_3982477588239858995);
}
void car_h_27(double *state, double *unused, double *out_3508039089433435846) {
  h_27(state, unused, out_3508039089433435846);
}
void car_H_27(double *state, double *unused, double *out_8067550553820738935) {
  H_27(state, unused, out_8067550553820738935);
}
void car_h_29(double *state, double *unused, double *out_8167869757925764834) {
  h_29(state, unused, out_8167869757925764834);
}
void car_H_29(double *state, double *unused, double *out_7694198863773995586) {
  H_29(state, unused, out_7694198863773995586);
}
void car_h_28(double *state, double *unused, double *out_5512504323007040596) {
  h_28(state, unused, out_5512504323007040596);
}
void car_H_28(double *state, double *unused, double *out_5670146192866025456) {
  H_28(state, unused, out_5670146192866025456);
}
void car_h_31(double *state, double *unused, double *out_746447100273609050) {
  h_31(state, unused, out_746447100273609050);
}
void car_H_31(double *state, double *unused, double *out_3356269486006507519) {
  H_31(state, unused, out_3356269486006507519);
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
