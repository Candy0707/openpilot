#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void live_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_9(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_12(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_35(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_32(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_33(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_H(double *in_vec, double *out_253707918231227515);
void live_err_fun(double *nom_x, double *delta_x, double *out_3712616161363344433);
void live_inv_err_fun(double *nom_x, double *true_x, double *out_6868264164934032823);
void live_H_mod_fun(double *state, double *out_4809382628585176464);
void live_f_fun(double *state, double dt, double *out_9221058930301962188);
void live_F_fun(double *state, double dt, double *out_2735593212132892264);
void live_h_4(double *state, double *unused, double *out_2172143796758812384);
void live_H_4(double *state, double *unused, double *out_1298460847615544270);
void live_h_9(double *state, double *unused, double *out_8414677113658411155);
void live_H_9(double *state, double *unused, double *out_8585679782879991740);
void live_h_10(double *state, double *unused, double *out_4355976851333897095);
void live_H_10(double *state, double *unused, double *out_3479887596144597020);
void live_h_12(double *state, double *unused, double *out_6937505773204704911);
void live_H_12(double *state, double *unused, double *out_5082797529427188726);
void live_h_35(double *state, double *unused, double *out_5298079628179606533);
void live_H_35(double *state, double *unused, double *out_4665122904988151646);
void live_h_32(double *state, double *unused, double *out_261436418058626311);
void live_H_32(double *state, double *unused, double *out_1210609842884983712);
void live_h_13(double *state, double *unused, double *out_6564189035169695647);
void live_H_13(double *state, double *unused, double *out_892302396528318849);
void live_h_14(double *state, double *unused, double *out_8414677113658411155);
void live_H_14(double *state, double *unused, double *out_8585679782879991740);
void live_h_33(double *state, double *unused, double *out_325943324606308883);
void live_H_33(double *state, double *unused, double *out_3585034875447685541);
void live_predict(double *in_x, double *in_P, double *in_Q, double dt);
}