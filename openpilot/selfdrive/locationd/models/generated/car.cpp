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
void err_fun(double *nom_x, double *delta_x, double *out_8046529048592508305) {
   out_8046529048592508305[0] = delta_x[0] + nom_x[0];
   out_8046529048592508305[1] = delta_x[1] + nom_x[1];
   out_8046529048592508305[2] = delta_x[2] + nom_x[2];
   out_8046529048592508305[3] = delta_x[3] + nom_x[3];
   out_8046529048592508305[4] = delta_x[4] + nom_x[4];
   out_8046529048592508305[5] = delta_x[5] + nom_x[5];
   out_8046529048592508305[6] = delta_x[6] + nom_x[6];
   out_8046529048592508305[7] = delta_x[7] + nom_x[7];
   out_8046529048592508305[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_128586990793215874) {
   out_128586990793215874[0] = -nom_x[0] + true_x[0];
   out_128586990793215874[1] = -nom_x[1] + true_x[1];
   out_128586990793215874[2] = -nom_x[2] + true_x[2];
   out_128586990793215874[3] = -nom_x[3] + true_x[3];
   out_128586990793215874[4] = -nom_x[4] + true_x[4];
   out_128586990793215874[5] = -nom_x[5] + true_x[5];
   out_128586990793215874[6] = -nom_x[6] + true_x[6];
   out_128586990793215874[7] = -nom_x[7] + true_x[7];
   out_128586990793215874[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_8558388936818076217) {
   out_8558388936818076217[0] = 1.0;
   out_8558388936818076217[1] = 0.0;
   out_8558388936818076217[2] = 0.0;
   out_8558388936818076217[3] = 0.0;
   out_8558388936818076217[4] = 0.0;
   out_8558388936818076217[5] = 0.0;
   out_8558388936818076217[6] = 0.0;
   out_8558388936818076217[7] = 0.0;
   out_8558388936818076217[8] = 0.0;
   out_8558388936818076217[9] = 0.0;
   out_8558388936818076217[10] = 1.0;
   out_8558388936818076217[11] = 0.0;
   out_8558388936818076217[12] = 0.0;
   out_8558388936818076217[13] = 0.0;
   out_8558388936818076217[14] = 0.0;
   out_8558388936818076217[15] = 0.0;
   out_8558388936818076217[16] = 0.0;
   out_8558388936818076217[17] = 0.0;
   out_8558388936818076217[18] = 0.0;
   out_8558388936818076217[19] = 0.0;
   out_8558388936818076217[20] = 1.0;
   out_8558388936818076217[21] = 0.0;
   out_8558388936818076217[22] = 0.0;
   out_8558388936818076217[23] = 0.0;
   out_8558388936818076217[24] = 0.0;
   out_8558388936818076217[25] = 0.0;
   out_8558388936818076217[26] = 0.0;
   out_8558388936818076217[27] = 0.0;
   out_8558388936818076217[28] = 0.0;
   out_8558388936818076217[29] = 0.0;
   out_8558388936818076217[30] = 1.0;
   out_8558388936818076217[31] = 0.0;
   out_8558388936818076217[32] = 0.0;
   out_8558388936818076217[33] = 0.0;
   out_8558388936818076217[34] = 0.0;
   out_8558388936818076217[35] = 0.0;
   out_8558388936818076217[36] = 0.0;
   out_8558388936818076217[37] = 0.0;
   out_8558388936818076217[38] = 0.0;
   out_8558388936818076217[39] = 0.0;
   out_8558388936818076217[40] = 1.0;
   out_8558388936818076217[41] = 0.0;
   out_8558388936818076217[42] = 0.0;
   out_8558388936818076217[43] = 0.0;
   out_8558388936818076217[44] = 0.0;
   out_8558388936818076217[45] = 0.0;
   out_8558388936818076217[46] = 0.0;
   out_8558388936818076217[47] = 0.0;
   out_8558388936818076217[48] = 0.0;
   out_8558388936818076217[49] = 0.0;
   out_8558388936818076217[50] = 1.0;
   out_8558388936818076217[51] = 0.0;
   out_8558388936818076217[52] = 0.0;
   out_8558388936818076217[53] = 0.0;
   out_8558388936818076217[54] = 0.0;
   out_8558388936818076217[55] = 0.0;
   out_8558388936818076217[56] = 0.0;
   out_8558388936818076217[57] = 0.0;
   out_8558388936818076217[58] = 0.0;
   out_8558388936818076217[59] = 0.0;
   out_8558388936818076217[60] = 1.0;
   out_8558388936818076217[61] = 0.0;
   out_8558388936818076217[62] = 0.0;
   out_8558388936818076217[63] = 0.0;
   out_8558388936818076217[64] = 0.0;
   out_8558388936818076217[65] = 0.0;
   out_8558388936818076217[66] = 0.0;
   out_8558388936818076217[67] = 0.0;
   out_8558388936818076217[68] = 0.0;
   out_8558388936818076217[69] = 0.0;
   out_8558388936818076217[70] = 1.0;
   out_8558388936818076217[71] = 0.0;
   out_8558388936818076217[72] = 0.0;
   out_8558388936818076217[73] = 0.0;
   out_8558388936818076217[74] = 0.0;
   out_8558388936818076217[75] = 0.0;
   out_8558388936818076217[76] = 0.0;
   out_8558388936818076217[77] = 0.0;
   out_8558388936818076217[78] = 0.0;
   out_8558388936818076217[79] = 0.0;
   out_8558388936818076217[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_911988302093934793) {
   out_911988302093934793[0] = state[0];
   out_911988302093934793[1] = state[1];
   out_911988302093934793[2] = state[2];
   out_911988302093934793[3] = state[3];
   out_911988302093934793[4] = state[4];
   out_911988302093934793[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_911988302093934793[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_911988302093934793[7] = state[7];
   out_911988302093934793[8] = state[8];
}
void F_fun(double *state, double dt, double *out_7907579765874062018) {
   out_7907579765874062018[0] = 1;
   out_7907579765874062018[1] = 0;
   out_7907579765874062018[2] = 0;
   out_7907579765874062018[3] = 0;
   out_7907579765874062018[4] = 0;
   out_7907579765874062018[5] = 0;
   out_7907579765874062018[6] = 0;
   out_7907579765874062018[7] = 0;
   out_7907579765874062018[8] = 0;
   out_7907579765874062018[9] = 0;
   out_7907579765874062018[10] = 1;
   out_7907579765874062018[11] = 0;
   out_7907579765874062018[12] = 0;
   out_7907579765874062018[13] = 0;
   out_7907579765874062018[14] = 0;
   out_7907579765874062018[15] = 0;
   out_7907579765874062018[16] = 0;
   out_7907579765874062018[17] = 0;
   out_7907579765874062018[18] = 0;
   out_7907579765874062018[19] = 0;
   out_7907579765874062018[20] = 1;
   out_7907579765874062018[21] = 0;
   out_7907579765874062018[22] = 0;
   out_7907579765874062018[23] = 0;
   out_7907579765874062018[24] = 0;
   out_7907579765874062018[25] = 0;
   out_7907579765874062018[26] = 0;
   out_7907579765874062018[27] = 0;
   out_7907579765874062018[28] = 0;
   out_7907579765874062018[29] = 0;
   out_7907579765874062018[30] = 1;
   out_7907579765874062018[31] = 0;
   out_7907579765874062018[32] = 0;
   out_7907579765874062018[33] = 0;
   out_7907579765874062018[34] = 0;
   out_7907579765874062018[35] = 0;
   out_7907579765874062018[36] = 0;
   out_7907579765874062018[37] = 0;
   out_7907579765874062018[38] = 0;
   out_7907579765874062018[39] = 0;
   out_7907579765874062018[40] = 1;
   out_7907579765874062018[41] = 0;
   out_7907579765874062018[42] = 0;
   out_7907579765874062018[43] = 0;
   out_7907579765874062018[44] = 0;
   out_7907579765874062018[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_7907579765874062018[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_7907579765874062018[47] = -dt*stiffness_front*state[0]/state[1];
   out_7907579765874062018[48] = -dt*stiffness_front*state[0]/state[1];
   out_7907579765874062018[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_7907579765874062018[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_7907579765874062018[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_7907579765874062018[52] = dt*stiffness_front*state[0]/state[1];
   out_7907579765874062018[53] = -9.8100000000000005*dt;
   out_7907579765874062018[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_7907579765874062018[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_7907579765874062018[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7907579765874062018[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7907579765874062018[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_7907579765874062018[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_7907579765874062018[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_7907579765874062018[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7907579765874062018[62] = 0;
   out_7907579765874062018[63] = 0;
   out_7907579765874062018[64] = 0;
   out_7907579765874062018[65] = 0;
   out_7907579765874062018[66] = 0;
   out_7907579765874062018[67] = 0;
   out_7907579765874062018[68] = 0;
   out_7907579765874062018[69] = 0;
   out_7907579765874062018[70] = 1;
   out_7907579765874062018[71] = 0;
   out_7907579765874062018[72] = 0;
   out_7907579765874062018[73] = 0;
   out_7907579765874062018[74] = 0;
   out_7907579765874062018[75] = 0;
   out_7907579765874062018[76] = 0;
   out_7907579765874062018[77] = 0;
   out_7907579765874062018[78] = 0;
   out_7907579765874062018[79] = 0;
   out_7907579765874062018[80] = 1;
}
void h_25(double *state, double *unused, double *out_947754056280646361) {
   out_947754056280646361[0] = state[6];
}
void H_25(double *state, double *unused, double *out_6365374486901983722) {
   out_6365374486901983722[0] = 0;
   out_6365374486901983722[1] = 0;
   out_6365374486901983722[2] = 0;
   out_6365374486901983722[3] = 0;
   out_6365374486901983722[4] = 0;
   out_6365374486901983722[5] = 0;
   out_6365374486901983722[6] = 1;
   out_6365374486901983722[7] = 0;
   out_6365374486901983722[8] = 0;
}
void h_24(double *state, double *unused, double *out_5582312650829774545) {
   out_5582312650829774545[0] = state[4];
   out_5582312650829774545[1] = state[5];
}
void H_24(double *state, double *unused, double *out_2807448888099660586) {
   out_2807448888099660586[0] = 0;
   out_2807448888099660586[1] = 0;
   out_2807448888099660586[2] = 0;
   out_2807448888099660586[3] = 0;
   out_2807448888099660586[4] = 1;
   out_2807448888099660586[5] = 0;
   out_2807448888099660586[6] = 0;
   out_2807448888099660586[7] = 0;
   out_2807448888099660586[8] = 0;
   out_2807448888099660586[9] = 0;
   out_2807448888099660586[10] = 0;
   out_2807448888099660586[11] = 0;
   out_2807448888099660586[12] = 0;
   out_2807448888099660586[13] = 0;
   out_2807448888099660586[14] = 1;
   out_2807448888099660586[15] = 0;
   out_2807448888099660586[16] = 0;
   out_2807448888099660586[17] = 0;
}
void h_30(double *state, double *unused, double *out_5442305784214271274) {
   out_5442305784214271274[0] = state[4];
}
void H_30(double *state, double *unused, double *out_551315854589633033) {
   out_551315854589633033[0] = 0;
   out_551315854589633033[1] = 0;
   out_551315854589633033[2] = 0;
   out_551315854589633033[3] = 0;
   out_551315854589633033[4] = 1;
   out_551315854589633033[5] = 0;
   out_551315854589633033[6] = 0;
   out_551315854589633033[7] = 0;
   out_551315854589633033[8] = 0;
}
void h_26(double *state, double *unused, double *out_2166457971466814685) {
   out_2166457971466814685[0] = state[7];
}
void H_26(double *state, double *unused, double *out_8339866267933511670) {
   out_8339866267933511670[0] = 0;
   out_8339866267933511670[1] = 0;
   out_8339866267933511670[2] = 0;
   out_8339866267933511670[3] = 0;
   out_8339866267933511670[4] = 0;
   out_8339866267933511670[5] = 0;
   out_8339866267933511670[6] = 0;
   out_8339866267933511670[7] = 1;
   out_8339866267933511670[8] = 0;
}
void h_27(double *state, double *unused, double *out_1656651264528051290) {
   out_1656651264528051290[0] = state[3];
}
void H_27(double *state, double *unused, double *out_1623447457210791878) {
   out_1623447457210791878[0] = 0;
   out_1623447457210791878[1] = 0;
   out_1623447457210791878[2] = 0;
   out_1623447457210791878[3] = 1;
   out_1623447457210791878[4] = 0;
   out_1623447457210791878[5] = 0;
   out_1623447457210791878[6] = 0;
   out_1623447457210791878[7] = 0;
   out_1623447457210791878[8] = 0;
}
void h_29(double *state, double *unused, double *out_1813837932879180435) {
   out_1813837932879180435[0] = state[1];
}
void H_29(double *state, double *unused, double *out_3336810184080342911) {
   out_3336810184080342911[0] = 0;
   out_3336810184080342911[1] = 1;
   out_3336810184080342911[2] = 0;
   out_3336810184080342911[3] = 0;
   out_3336810184080342911[4] = 0;
   out_3336810184080342911[5] = 0;
   out_3336810184080342911[6] = 0;
   out_3336810184080342911[7] = 0;
   out_3336810184080342911[8] = 0;
}
void h_28(double *state, double *unused, double *out_9091794698956752103) {
   out_9091794698956752103[0] = state[0];
}
void H_28(double *state, double *unused, double *out_8419209201149873485) {
   out_8419209201149873485[0] = 1;
   out_8419209201149873485[1] = 0;
   out_8419209201149873485[2] = 0;
   out_8419209201149873485[3] = 0;
   out_8419209201149873485[4] = 0;
   out_8419209201149873485[5] = 0;
   out_8419209201149873485[6] = 0;
   out_8419209201149873485[7] = 0;
   out_8419209201149873485[8] = 0;
}
void h_31(double *state, double *unused, double *out_6473811492831669474) {
   out_6473811492831669474[0] = state[8];
}
void H_31(double *state, double *unused, double *out_6334728525025023294) {
   out_6334728525025023294[0] = 0;
   out_6334728525025023294[1] = 0;
   out_6334728525025023294[2] = 0;
   out_6334728525025023294[3] = 0;
   out_6334728525025023294[4] = 0;
   out_6334728525025023294[5] = 0;
   out_6334728525025023294[6] = 0;
   out_6334728525025023294[7] = 0;
   out_6334728525025023294[8] = 1;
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
void car_err_fun(double *nom_x, double *delta_x, double *out_8046529048592508305) {
  err_fun(nom_x, delta_x, out_8046529048592508305);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_128586990793215874) {
  inv_err_fun(nom_x, true_x, out_128586990793215874);
}
void car_H_mod_fun(double *state, double *out_8558388936818076217) {
  H_mod_fun(state, out_8558388936818076217);
}
void car_f_fun(double *state, double dt, double *out_911988302093934793) {
  f_fun(state,  dt, out_911988302093934793);
}
void car_F_fun(double *state, double dt, double *out_7907579765874062018) {
  F_fun(state,  dt, out_7907579765874062018);
}
void car_h_25(double *state, double *unused, double *out_947754056280646361) {
  h_25(state, unused, out_947754056280646361);
}
void car_H_25(double *state, double *unused, double *out_6365374486901983722) {
  H_25(state, unused, out_6365374486901983722);
}
void car_h_24(double *state, double *unused, double *out_5582312650829774545) {
  h_24(state, unused, out_5582312650829774545);
}
void car_H_24(double *state, double *unused, double *out_2807448888099660586) {
  H_24(state, unused, out_2807448888099660586);
}
void car_h_30(double *state, double *unused, double *out_5442305784214271274) {
  h_30(state, unused, out_5442305784214271274);
}
void car_H_30(double *state, double *unused, double *out_551315854589633033) {
  H_30(state, unused, out_551315854589633033);
}
void car_h_26(double *state, double *unused, double *out_2166457971466814685) {
  h_26(state, unused, out_2166457971466814685);
}
void car_H_26(double *state, double *unused, double *out_8339866267933511670) {
  H_26(state, unused, out_8339866267933511670);
}
void car_h_27(double *state, double *unused, double *out_1656651264528051290) {
  h_27(state, unused, out_1656651264528051290);
}
void car_H_27(double *state, double *unused, double *out_1623447457210791878) {
  H_27(state, unused, out_1623447457210791878);
}
void car_h_29(double *state, double *unused, double *out_1813837932879180435) {
  h_29(state, unused, out_1813837932879180435);
}
void car_H_29(double *state, double *unused, double *out_3336810184080342911) {
  H_29(state, unused, out_3336810184080342911);
}
void car_h_28(double *state, double *unused, double *out_9091794698956752103) {
  h_28(state, unused, out_9091794698956752103);
}
void car_H_28(double *state, double *unused, double *out_8419209201149873485) {
  H_28(state, unused, out_8419209201149873485);
}
void car_h_31(double *state, double *unused, double *out_6473811492831669474) {
  h_31(state, unused, out_6473811492831669474);
}
void car_H_31(double *state, double *unused, double *out_6334728525025023294) {
  H_31(state, unused, out_6334728525025023294);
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
