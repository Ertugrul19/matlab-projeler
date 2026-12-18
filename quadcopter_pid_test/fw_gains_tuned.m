function g = fw_gains_tuned()
% FW_GAINS_TUNED  fw_sim.m ile DOGRULANMIS ayar (firmware birimi: us).
%
% Model (kullanicinin verdigi olculer, 2026-08-30):
%   quad_params : m = 0.982 kg,  L = 0.220 m,  Ixx = Iyy = 0.018 kg m^2
%   fw_model_params : F_motor_max = 7.85 N/motor (~800 gf; A2212 1000KV + 10x4.7, 3S)
%   -> us_hover ~ 1599,  us->itki egimi (hover) ~ 0.0097 N/us
%
% 8 deg roll basamak cevabi (fw_sim):
%   rise 0.38 s | overshoot ~1 %% | settle 0.69 s | mix tepe 25 us (limit 150)
%   pitch benzer; yaw rate (40 dps): rise 0.65 s, OS <1 %%
% Gurbuzluk: Ixx x0.7..x2.0, F_motor 6.5..9.5 N, gurultu x2 -> hepsinde stabil,
%   en kotu overshoot %7 (Ixx x2, yani atalet tahminimin 2 kati cikarsa).
%
% Neden Ki=0: firmware "level mode"; kucuk Ki bile adim cevabina yavas kuyruk +
%   overshoot ekliyor. Havada kalici aci ofseti (CG/itki dengesizligi) kalirsa:
%   Ki = 0.3, integral_limit = 8  dene (en fazla ~2.4 us katki).
%
% !!! Once  fw_sim(fw_gains_tuned(), struct('plot',true))  ile bak. Sonra
%     pervanesiz bench -> bagli/elde -> hover. F_motor_max hala tahmin:
%     statik itki testi yap ya da ESP32/SD logu -> identify_rate_plant, sonra
%     quad_params.m + fw_model_params.m guncelle ve fw_sim'i tekrar kostur.
g.roll  = fw_pid_new(3.0, 0.0, 0.75, 10.0, 150.0);
g.pitch = fw_pid_new(3.0, 0.0, 0.75, 10.0, 150.0);
g.yaw   = fw_pid_new(3.0, 0.0, 0.00, 20.0,  40.0);   % rate loop, D yok
end
