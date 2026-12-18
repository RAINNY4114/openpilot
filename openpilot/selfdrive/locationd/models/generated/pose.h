#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_1781437850168384965);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6392303590005086474);
void pose_H_mod_fun(double *state, double *out_3312114714591165980);
void pose_f_fun(double *state, double dt, double *out_1982319541855521272);
void pose_F_fun(double *state, double dt, double *out_3559714473661462881);
void pose_h_4(double *state, double *unused, double *out_8164295611538893561);
void pose_H_4(double *state, double *unused, double *out_2535967092160792741);
void pose_h_10(double *state, double *unused, double *out_46457509104738825);
void pose_H_10(double *state, double *unused, double *out_7362561246143027650);
void pose_h_13(double *state, double *unused, double *out_8530965293923350585);
void pose_H_13(double *state, double *unused, double *out_676306733171540060);
void pose_h_14(double *state, double *unused, double *out_8162951494438401606);
void pose_H_14(double *state, double *unused, double *out_1427273764178691788);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}