% generate_matlab_allan_golden.m
%
% Generate matlab_reference_allan_curve.csv from matlab_reference_input.csv
% using the user-provided AllanVar.m (references/matlab/imu_allan).
%
% Conventions match ErrorModel.m:
%   Timestamp = data(:,1)
%   IMUdata   = [data(:,2:4) data(:,5:7)]
%   fs        = 1 / mean(diff(Timestamp))
%   t0        = 1 / fs
%   maxNumM   = 100
%
% Run from repository root:
%   matlab -batch "run('tests/fixtures/imu_allan/generate_matlab_allan_golden.m')"
%
% Or from this directory:
%   matlab -batch "generate_matlab_allan_golden"

function generate_matlab_allan_golden()
    this_dir = fileparts(mfilename('fullpath'));
    repo_root = fullfile(this_dir, '..', '..', '..');
    ref_dir = fullfile(repo_root, 'references', 'matlab', 'imu_allan');
    addpath(ref_dir);

    input_csv = fullfile(this_dir, 'matlab_reference_input.csv');
    output_csv = fullfile(this_dir, 'matlab_reference_allan_curve.csv');

    if ~isfile(input_csv)
        error('Missing input fixture: %s', input_csv);
    end

    data = readmatrix(input_csv);
    Timestamp = data(:, 1);
    IMUdata = [data(:, 2:4), data(:, 5:7)];

    fs = 1 / mean(diff(Timestamp));
    t0 = 1 / fs;
    maxNumM = 100;

    arw_tau_lim = 1e2;
    arrw_tau_lim = 1e1;
    gb_tau_lim = [1e0, 1e3];
    vrw_tau_lim = 1e2;
    acrw_tau_lim = 1e1;
    ab_tau_lim = [1e0, 1e3];

    % Gyro axes 1..3
    gyro_N = zeros(1, 3);
    gyro_K = zeros(1, 3);
    gyro_B = zeros(1, 3);
    gyro_tauB = zeros(1, 3);
    tau_gyro = [];
    adev_gyro = [];

    for g = 1:3
        [tau_g, adev_g, N, K, B, tauB] = AllanVar(t0, IMUdata(:, g), maxNumM, ...
            arw_tau_lim, arrw_tau_lim, gb_tau_lim);
        if g == 1
            tau_gyro = tau_g;
            adev_gyro = zeros(numel(tau_g), 3);
        end
        adev_gyro(:, g) = adev_g;
        gyro_N(g) = N;
        gyro_K(g) = K;
        gyro_B(g) = B;
        gyro_tauB(g) = tauB;
    end

    % Accel axes 4..6 -> report columns 1..3
    accel_N = zeros(1, 3);
    accel_K = zeros(1, 3);
    accel_B = zeros(1, 3);
    accel_tauB = zeros(1, 3);
    tau_accel = [];
    adev_accel = [];

    for a = 4:6
        [tau_a, adev_a, N, K, B, tauB] = AllanVar(t0, IMUdata(:, a), maxNumM, ...
            vrw_tau_lim, acrw_tau_lim, ab_tau_lim);
        idx = a - 3;
        if a == 4
            tau_accel = tau_a;
            adev_accel = zeros(numel(tau_a), 3);
        end
        adev_accel(:, idx) = adev_a;
        accel_N(idx) = N;
        accel_K(idx) = K;
        accel_B(idx) = B;
        accel_tauB(idx) = tauB;
    end

    if numel(tau_gyro) ~= numel(tau_accel)
        error('Gyro and accel tau vectors differ in length (%d vs %d).', ...
            numel(tau_gyro), numel(tau_accel));
    end

    n = numel(tau_gyro);
    m = round(tau_gyro / t0);
    m = max(m, 1);

    T = table( ...
        tau_gyro, m, ...
        adev_gyro(:, 1), adev_gyro(:, 2), adev_gyro(:, 3), ...
        adev_accel(:, 1), adev_accel(:, 2), adev_accel(:, 3), ...
        repmat(gyro_N(1), n, 1), repmat(gyro_N(2), n, 1), repmat(gyro_N(3), n, 1), ...
        repmat(gyro_K(1), n, 1), repmat(gyro_K(2), n, 1), repmat(gyro_K(3), n, 1), ...
        repmat(gyro_B(1), n, 1), repmat(gyro_B(2), n, 1), repmat(gyro_B(3), n, 1), ...
        repmat(gyro_tauB(1), n, 1), repmat(gyro_tauB(2), n, 1), repmat(gyro_tauB(3), n, 1), ...
        repmat(accel_N(1), n, 1), repmat(accel_N(2), n, 1), repmat(accel_N(3), n, 1), ...
        repmat(accel_K(1), n, 1), repmat(accel_K(2), n, 1), repmat(accel_K(3), n, 1), ...
        repmat(accel_B(1), n, 1), repmat(accel_B(2), n, 1), repmat(accel_B(3), n, 1), ...
        repmat(accel_tauB(1), n, 1), repmat(accel_tauB(2), n, 1), repmat(accel_tauB(3), n, 1), ...
        'VariableNames', { ...
        'tau_s', 'cluster_size_m', ...
        'gyro_x_adev', 'gyro_y_adev', 'gyro_z_adev', ...
        'accel_x_adev', 'accel_y_adev', 'accel_z_adev', ...
        'gyro_x_N', 'gyro_y_N', 'gyro_z_N', ...
        'gyro_x_K', 'gyro_y_K', 'gyro_z_K', ...
        'gyro_x_B', 'gyro_y_B', 'gyro_z_B', ...
        'gyro_x_tauB', 'gyro_y_tauB', 'gyro_z_tauB', ...
        'accel_x_N', 'accel_y_N', 'accel_z_N', ...
        'accel_x_K', 'accel_y_K', 'accel_z_K', ...
        'accel_x_B', 'accel_y_B', 'accel_z_B', ...
        'accel_x_tauB', 'accel_y_tauB', 'accel_z_tauB'});

    writetable(T, output_csv);
    fprintf('Wrote %s (%d rows, t0=%.17g s, fs=%.6g Hz)\n', ...
        output_csv, n, t0, fs);
end
