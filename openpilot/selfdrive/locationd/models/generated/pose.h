#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_4609995699708209030);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_846498770961814857);
void pose_H_mod_fun(double *state, double *out_8480508877315332921);
void pose_f_fun(double *state, double dt, double *out_3924421773068758435);
void pose_F_fun(double *state, double dt, double *out_4389506787646319273);
void pose_h_4(double *state, double *unused, double *out_7900229132957898368);
void pose_H_4(double *state, double *unused, double *out_6194427986550311123);
void pose_h_10(double *state, double *unused, double *out_1501509748922754826);
void pose_H_10(double *state, double *unused, double *out_405671699547996788);
void pose_h_13(double *state, double *unused, double *out_7045643975100234741);
void pose_H_13(double *state, double *unused, double *out_8418560623856716469);
void pose_h_14(double *state, double *unused, double *out_9168456042374868013);
void pose_H_14(double *state, double *unused, double *out_9169527654863868197);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}