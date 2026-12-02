clear all;close all;clc

pkg load symbolic

syms s L R Je Be Ke Kt n Kpot real

G1 = 1/(R + s*L)

G2 = 1/(Be + s*Je)

L1 = - G1 * Kt * G2 * Ke

L2 = - G2 * n/s * Kpot * G1 * Kt

D = 1 - (L1+L2)

% FUNCION DE TRANSFERENCIA DE LA ENTRADA

P1E = G1 * Kt * G2 * n/s

D1E = 1;

FdTE = factor(P1E*D1E/D)

% FUNCION DE TRANSFERENCIA DE LA PERTURBACIÓN

P1P = - G2 * n * 1/s

D1P = 1;

FdTP = factor(P1P*D1P/D)
