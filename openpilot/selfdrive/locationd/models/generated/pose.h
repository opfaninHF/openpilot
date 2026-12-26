#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_4475912011732331018);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_7022916006218880006);
void pose_H_mod_fun(double *state, double *out_6887889948019441683);
void pose_f_fun(double *state, double dt, double *out_1829356182149583894);
void pose_F_fun(double *state, double dt, double *out_8768946676205082287);
void pose_h_4(double *state, double *unused, double *out_867208266294669837);
void pose_H_4(double *state, double *unused, double *out_2273262911090125319);
void pose_h_10(double *state, double *unused, double *out_2793165276117471442);
void pose_H_10(double *state, double *unused, double *out_7376075252114630934);
void pose_h_13(double *state, double *unused, double *out_6788035262414467832);
void pose_H_13(double *state, double *unused, double *out_939010914242207482);
void pose_h_14(double *state, double *unused, double *out_5600643327373963212);
void pose_H_14(double *state, double *unused, double *out_1689977945249359210);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}