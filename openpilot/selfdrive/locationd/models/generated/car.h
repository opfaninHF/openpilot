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
void car_err_fun(double *nom_x, double *delta_x, double *out_4171565380324662365);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_5177994282617803770);
void car_H_mod_fun(double *state, double *out_3024361673476352035);
void car_f_fun(double *state, double dt, double *out_8629200961002540730);
void car_F_fun(double *state, double dt, double *out_3387656005091153337);
void car_h_25(double *state, double *unused, double *out_2924047382507159070);
void car_H_25(double *state, double *unused, double *out_8925359440343169630);
void car_h_24(double *state, double *unused, double *out_5269925067193950785);
void car_H_24(double *state, double *unused, double *out_1674030622492359924);
void car_h_30(double *state, double *unused, double *out_8169314971741193732);
void car_H_30(double *state, double *unused, double *out_4397663110215561432);
void car_h_26(double *state, double *unused, double *out_5900735121148552550);
void car_H_26(double *state, double *unused, double *out_5183856121469113406);
void car_h_27(double *state, double *unused, double *out_2077625885153686575);
void car_H_27(double *state, double *unused, double *out_2222899798415136521);
void car_h_29(double *state, double *unused, double *out_3167641704080348087);
void car_H_29(double *state, double *unused, double *out_4907894454529953616);
void car_h_28(double *state, double *unused, double *out_5357517549275014238);
void car_H_28(double *state, double *unused, double *out_174504562539576958);
void car_h_31(double *state, double *unused, double *out_3846787843843191866);
void car_H_31(double *state, double *unused, double *out_4557648019235761930);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}