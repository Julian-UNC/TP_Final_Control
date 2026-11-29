   clear all;close all;clc

   pkg load control
   s = tf('s');

   % TREN DE ENGRANAJES REDCUTOR

   % Modelo: 406769
   % Relación de transformación; 100:1
   TLmax=4.5; %N*m
   J_t = 0.31 * 0.0001/1000; % Kg/m^2
   B_t = 0; %Según datasheet
   n = 1/71;


   %  MOTOR
   % Modelo:  339152
   Wnom=9690*2*pi/60; %velocidad Nominal en Rad/s
   R = 1.53;     % Ohm
   L_ind= 0.186e-3; % H
   Ke = 1/(460 * 2*pi/60); % rad/(seg*V)
   Kt = 20.8e-3; % Nm/A
   J_m = 14.7 * 0.0001/1000; % Kg/m^2
   B_m = 0.7325e-6; %según datasheet


   %CARGA
   %Brazo Robotico
   TL=TLmax*0.5;      %Torque de Carga en N*m como el 50% de la carga maxima del tren reductor
   L_brazo = 0.35;    %Longitud del Brazo en metros
   g = 9.81;          % gravedad m/s^2

   mL=TL/(g*(L_brazo/2));     %Masa Equivalente del Brazo en Kg (con centro de graverdad en L_brazo/2)
   J_l =(1/3)*mL*(L_brazo)^2; %Inercia de la Carga en el eje secundario en Kg/m^2

   WL=Wnom*n;      %Velocidad Nominal en el Eje Secundaro en Rad/s
   B_l = TL/WL;    %Friccion de la carga en el eje secundario en N*m*s/rad



   Je = J_m + J_t + J_l*n^2;  %Inercia equivalente
   Be = B_m + B_t + B_l*n^2;  %Friccion equivalente


   %SENSOR DE POSICION
   %Potenciometro:
   Vref=24; %Tension de Referencia del Potenciometro
   Kpot = Vref/(20*pi); % V/rad realimentación(Ganancia del Potenciometro)


   %SETs POINTs
   V_step=0.4; %V
   V_ramp=0.4; %V

   %Torque de Perturbacion Externa
   TL_per=TL;
   TL_eq = TL_per * n; %Torque Reflejado al Eje del Motor

   %SISTEMA A LAZO CERRADO SIN COMPENSADOR
   %Algebra de Bloques :
   G1 = 1/(R + s*L_ind);
   G2 = 1/(Be + s*Je);
   F1 = feedback(G1*Kt*G2,Ke);
   F2 = F1*n/s;
   L = minreal(F2 * Kpot); %FDT de Lazo Abierto
   FdT = minreal(feedback(F2,Kpot));% Theta(s)/Vin(s)

   %Mason para la FDT de la Pertubacion:
   L1=-Ke*Kt*G1*G2;
   L2=-G2*n*(1/s)*Kpot*G1*Kt;
   P1=-G2*n/s;
   Delta=1-(L1+L2); %Ecuacion Caracterisitca de Todo el Sistema no Compensado
   FdT_per=minreal(P1/Delta); % Theta(s)/Text(s)



   disp('==========================================================================')
   disp('===============FUNCION DE TRANSFERNCIA DE LAZO CERRADO====================')
   disp('==========================================================================')
   FdT%FDT de Lazo Cerrado
   disp("Polos de Lazo Cerrado:");
   disp(pole(FdT));
   disp("Ceros de Lazo Cerrado:");
   disp(zero(FdT));
   if(isstable(FdT))
     disp("El sistema a lazo cerrado es estable.");
   else
     disp("El sistema a lazo cerrado es inestable.");

   endif

   %Mapa de Polos de Lazo cerrado
   figure(1)
   pzmap(FdT,'r');
   sgrid on;
   title("Polos y Ceros de Lazo Cerrado del Sistema no compensado");

   %Lugar de Raices del Sistema
   figure(2)
   rlocus(L); grid on; title("LGR del sistema no compensado")



   %Simulaciones de Respuestas Temporales
   t = 0:0.01:20;
   %Entradas de Tension
   u_step = V_step*ones(size(t));
   u_ramp = V_ramp*t;
   %Entrada de Perturbacion
   u_per = TL_eq*ones(size(t));

   %Referencias Ideales de Posicion Angular en Radianes
   ref_step = u_step / Kpot;
   ref_ramp = u_ramp / Kpot;

   %Respuestas Del Sistema
   [y_step,t]=lsim(FdT,u_step,t);
   [y_ramp,t]=lsim(FdT,u_ramp,t);
   [y_per,t]=lsim(FdT_per,u_per,t);


   %Grafico de Respuestas sin Pertubacion
   figure(3);
   subplot(2,1,1);
   plot(t,y_step,'r', 'LineWidth', 1.5); hold on;
   plot(t, ref_step, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta al Escalon no compensada")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   subplot(2,1,2);
   plot(t,y_ramp,'r', 'LineWidth', 1.5); hold on;
   plot(t, ref_ramp, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta a la Rampa no compensada")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   %Grafico de Respuestas con el Efecto de la Pertubacion
   figure(4);
   subplot(2,1,1);
   plot(t,y_step+y_per,'r','LineWidth', 1.5); hold on;
   plot(t, ref_step, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta al Escalon no compensada con Perturbacion Constante")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   subplot(2,1,2);
   plot(t,y_ramp+y_per,'r', 'LineWidth', 1.5); hold on;
   plot(t, ref_ramp, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta a la Rampa no compensada con Perturbacion Constante")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');



   disp('==========================================================================')
   disp('===============ESPECIFICACIONES DEL SISTEMA NO COMPENSADO=================')
   disp('==========================================================================')


   disp('Errores en regimen permanente:')
   disp('------------------------------')
   disp('Para Entrada Escalon:')
   K_p = dcgain(L)
   ess_step = 1/(1+K_p)
   disp('Para Entrada de Rampa:')
   K_v = dcgain(minreal(s*L))
   ess_ramp = 1/K_v
   disp('------------------------------')
   disp('Sobrepasamiento Mp(%):')
   disp('------------------------------')
   y_final = y_step(end);
   y_max = max(y_step);
   Mp=100*(y_max-y_final)/y_final

   disp('--------------------------------')
   disp('Tiempo de Establecimiento ts(s):')
   disp('--------------------------------')
   banda_error = abs(y_step - y_final);
   indices_fuera = find(banda_error > (0.02 * y_final));  %calcula la ventana del 2% del valor final y busca todas las posiciones en el vector donde el error es mayor al 2%
   if isempty(indices_fuera)
     ts = t(1);
   else % ultimo tiempo en que la señal estuvo fuera de la banda del 2%
     ts = t(indices_fuera(end))
   endif

   disp('-------------------------------------')
   disp('Rechazo a las Pertubaciones Externas:')
   disp('-------------------------------------')
   TL_final=dcgain(TL_eq*FdT_per)
   if(TL_final==0)
    disp('El Sistema Rechaza las Perturbaciones Externas Constantes');
   else
    disp('El Sistema NO Rechaza las Perturbaciones Externas Constantes');

 endif









   % DISEÑO DEL COMPENSADOR PID IDEAL
   close all;clc
   disp('')
   disp('===================================');
   disp('=======DISEÑO DEL PID IDEAL========');
   disp('===================================');

   polos_LA=pole(L);    %Polos De Lazo Abierto
   z1=abs(polos_LA(2)); %Ponemos el Cero del Compensador en el Polo dominante de Lazo Abierto para Cancelarlo
   z2=0.1;
   Kc=1;

   disp('Constantes:');
   Kp=Kc*(z1+z2)
   Ki=Kc*z1*z2
   Kd=Kc
   disp('')
   disp('==========================================================================')
   disp('================FUNCION DE TRANSFERNCIA DEL PID IDEAL=====================')
   disp('==========================================================================')
   C=Kp+Ki/s+Kd*s


   disp('')
   disp('==========================================================================')
   disp('=========FUNCION DE TRANSFERNCIA DEL SISTEMA CON PID IDEAL================')
   disp('==========================================================================')
   FDTC = minreal(feedback(C*F2,Kpot))
      disp("Polos de Lazo Cerrado:");
   disp(pole(FDTC));
   disp("Ceros de Lazo Cerrado:");
   disp(zero(FDTC));
   if(isstable(FDTC))
     disp("El sistema con PID ideal es estable.");
   else
     disp("El sistema con PID ideal es inestable.");

   endif

   %Mapa de Polos de Lazo cerrado
   figure(5)
   pzmap(FDTC,'g');
   sgrid on;
   title("Polos y Ceros de Lazo con PID ideal");
   legend('Polos', 'Ceros');

   %Lugar de Raices del Sistema
   figure(6)
   rlocus(C*L/Kd); grid on; title("LGR con PID ideal");




   disp('')
   disp('==========================================================================')
   disp('===============ESPECIFICACIONES DEL SISTEMA CON PID IDEAL=================')
   disp('==========================================================================')
   info_FDTC=stepinfo(FDTC);

   disp('')
   disp('Errores en regimen permanente:')
   disp('------------------------------')
   disp('Para Entrada Escalon:')
   K_pIdeal = dcgain(L*C)
   ess_step_ideal = 1/(1+K_pIdeal)
   disp('Para Entrada de Rampa:')
   K_vIdeal = dcgain(minreal(s*L*C))
   ess_ramp_ideal = 1/K_vIdeal

   disp('')
   disp('------------------------------')
   disp('Sobrepasamiento Mp(%):')
   disp('------------------------------')
   Mp_ideal=info_FDTC.Overshoot



   disp('')
   disp('--------------------------------')
   disp('Tiempo de Establecimiento ts(s):')
   disp('--------------------------------')
   ts_ideal = info_FDTC.SettlingTime


   disp('')
   disp('-------------------------------------')
   disp('Rechazo a las Pertubaciones Externas:')
   disp('-------------------------------------')
   FDTC_per=minreal(P1/(1-(L1+L2*C)));
   TL_final_ideal=dcgain(TL_eq*FDTC_per)
   if(TL_final_ideal==0)
    disp('El Sistema Rechaza las Perturbaciones Externas Constantes');
   else
    disp('El Sistema NO Rechaza las Perturbaciones Externas Constantes');
   endif




   [yc_step,t]= lsim(FDTC,u_step,t);
   [yc_ramp,t]= lsim(FDTC,u_ramp,t);

   figure(7);
   subplot(2,1,1);
   plot(t,yc_step,'g','LineWidth', 1.5); hold on;
   plot(t, ref_step, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta al Escalon con PID ideal")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   subplot(2,1,2);
   plot(t,yc_ramp,'g', 'LineWidth', 1.5); hold on;
   plot(t, ref_ramp, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta a la Rampa con PID ideal")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');







   % CÁLCULO DEL PID REAL
   disp('')
   disp('')
   disp('')
   disp('===================================');
   disp('=======DISEÑO DEL PID REAL=========');
   disp('===================================');



   disp('Constantes y componentes:');
   disp('-------------------------');
   disp('Accion Propocional:');
   disp('-------------------------');

   Rp= 10e3
   Rfp = Kp * Rp %Valor Calculado
   Rfp_real = 270e3 %Valor comercial adoptado

   Kp_real = Rfp_real/Rp

   disp('')
   disp('-------------------------');
   disp('Accion Inegral:');
   disp('-------------------------');
   Ci= 680e-9
   Ri  = 1/(Ki*Ci)
   Ri_real = 560e3

   Ki_real = 1/(Ri_real*Ci)

   disp('')
   disp('-------------------------');
   disp('Accion Derivativa:');
   disp('-------------------------');
   Cd= 1e-6
   Rd= 1e6

   Kd_real = Rd*Cd

   disp('')
   disp('==========================================================================')
   disp('================FUNCION DE TRANSFERNCIA DEL PID REAL======================')
   disp('==========================================================================')
   C_real=Kp_real+Ki_real/s+Kd_real*s


   disp('')
   disp('==========================================================================')
   disp('=========FUNCION DE TRANSFERNCIA DEL SISTEMA CON PID REAL=================')
   disp('==========================================================================')
   FDTC_real = minreal(feedback(C_real*F2,Kpot))
   disp("Polos de Lazo Cerrado:");
   disp(pole(FDTC_real));
   disp("Ceros de Lazo Cerrado:");
   disp(zero(FDTC_real));
   if(isstable(FDTC_real))
     disp("El sistema con PID real es estable.");
   else
     disp("El sistema con PID real es inestable.");
   endif

   %Mapa de Polos de Lazo cerrado
   figure(8)
   pzmap(FDTC_real,'g');
   sgrid on;
   title("Polos y Ceros de Lazo con PID real");
   legend('Polos', 'Ceros');

   %Lugar de Raices del Sistema
   figure(9)
   rlocus(C_real*L/Kd_real); grid on; title("LGR con PID real");


   disp('')
   disp('==========================================================================')
   disp('===============ESPECIFICACIONES DEL SISTEMA CON PID REAL=================')
   disp('==========================================================================')
   info_FDTC_real=stepinfo(FDTC_real);

   disp('')
   disp('Errores en regimen permanente:')
   disp('------------------------------')
   disp('Para Entrada Escalon:')
   K_pReal = dcgain(L*C_real)
   ess_step_Real = 1/(1+K_pReal)
   disp('Para Entrada de Rampa:')
   K_vReal = dcgain(minreal(s*L*C_real))
   ess_ramp_Real = 1/K_vReal

   disp('')
   disp('------------------------------')
   disp('Sobrepasamiento Mp(%):')
   disp('------------------------------')
   Mp_real=info_FDTC_real.Overshoot

   disp('')
   disp('--------------------------------')
   disp('Tiempo de Establecimiento ts(s):')
   disp('--------------------------------')
   ts_real = info_FDTC_real.SettlingTime


   disp('')
   disp('-------------------------------------')
   disp('Rechazo a las Pertubaciones Externas:')
   disp('-------------------------------------')
   FDTC_per_Real=minreal(P1/(1-(L1+L2*C_real)));
   TL_final_Real=dcgain(TL_eq*FDTC_per_Real)
   if(TL_final_Real==0)
    disp('El Sistema Rechaza las Perturbaciones Externas Constantes');
   else
    disp('El Sistema NO Rechaza las Perturbaciones Externas Constantes');
   endif



   [yreal_step,t]= lsim(FDTC_real,u_step,t);
   [yreal_ramp,t]= lsim(FDTC_real,u_ramp,t);
   [yreal_per,t]= lsim(FDTC_per_Real,u_per,t);

   figure(10);
   subplot(2,1,1);
   plot(t,yreal_step,'r','LineWidth', 1.5); hold on;
   plot(t, ref_step, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta al Escalon con PID real")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   subplot(2,1,2);
   plot(t,yreal_ramp,'r', 'LineWidth', 1.5); hold on;
   plot(t, ref_ramp, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta a la Rampa con PID real")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');


   figure(11);
   subplot(2,1,1);
   plot(t,yreal_step+yreal_per,'r','LineWidth', 1.5); hold on;
   plot(t, ref_step, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta al Escalon con PID Real y Pertubacion Constante")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');

   subplot(2,1,2);
   plot(t,yreal_ramp+yreal_per,'r', 'LineWidth', 1.5); hold on;
   plot(t, ref_ramp, '--k', 'LineWidth', 1.2); hold off;
   grid on; title("Respuesta a la Rampa con PID Real y Pertubacion Constante")
   xlabel('Tiempo[s]'); ylabel('Angulo[rad]');
   legend('Respuesta y(t)', 'Referencia r(t)', 'Location', 'southeast');


