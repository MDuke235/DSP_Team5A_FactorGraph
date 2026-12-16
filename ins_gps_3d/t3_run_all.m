%% =========================================================================
%  TASK 3 - CHẠY MỘT LỆNH (Current Folder = ins_gps_3d):   t3_run_all
%  1) chạy Baseline trên mọi kịch bản trong ../data/advanced
%  2) vẽ hình phân tích điểm vỡ     3) sinh báo cáo markdown
%  Kết quả nằm trong ins_gps_3d/results_task3/
% =========================================================================
clear; clc; close all;
R = t3_run_baseline('../data/advanced', 'results_task3');
t3_plot_failures(R, 'results_task3');
t3_make_report(R, 'results_task3');
