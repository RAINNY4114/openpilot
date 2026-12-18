#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_3213421817887331182);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_2246742238826971845);
void car_H_mod_fun(double *state, double *out_6848672162774912239);
void car_f_fun(double *state, double dt, double *out_4953780150229616369);
void car_F_fun(double *state, double dt, double *out_4920507852593505342);
void car_h_25(double *state, double *unused, double *out_8509712357094281491);
void car_H_25(double *state, double *unused, double *out_7723980907113915219);
void car_h_24(double *state, double *unused, double *out_1022023401439993258);
void car_H_24(double *state, double *unused, double *out_7164837567793313261);
void car_h_30(double *state, double *unused, double *out_9111130514707645045);
void car_H_30(double *state, double *unused, double *out_8204430208088387770);
void car_h_26(double *state, double *unused, double *out_8508063726150949752);
void car_H_26(double *state, double *unused, double *out_3982477588239858995);
void car_h_27(double *state, double *unused, double *out_3508039089433435846);
void car_H_27(double *state, double *unused, double *out_8067550553820738935);
void car_h_29(double *state, double *unused, double *out_8167869757925764834);
void car_H_29(double *state, double *unused, double *out_7694198863773995586);
void car_h_28(double *state, double *unused, double *out_5512504323007040596);
void car_H_28(double *state, double *unused, double *out_5670146192866025456);
void car_h_31(double *state, double *unused, double *out_746447100273609050);
void car_H_31(double *state, double *unused, double *out_3356269486006507519);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}