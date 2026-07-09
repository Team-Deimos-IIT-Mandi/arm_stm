% tune_pid_interactive.m
% =============================================================================
% Interactive MATLAB tool to tune PID gains for all 6 joints of the robot arm.
% Talk to the STM32 over serial, records step response data, performs transfer
% function identification, designs optimized PID gains, and updates the arm.
% =============================================================================

clear; clc; close all;

% ----------------- JOINT CONFIGURATION DATA -----------------
joint_names = {"M1 (Link 1)", "M2 (Link 2)", "M3 (Link 3)", "Pitch", "Roll", "Z-Axis"};
% Default safe travel midpoint to start step test from
start_positions = [64.0, 60.0, 0.0, 0.0, 180.0, 0.0]; 
% Default step amplitudes (degrees)
default_step_amps = [5.0, 5.0, 20.0, 15.0, 20.0, 20.0];
% Target Bandwidth (rad/s) for pidtune
default_bandwidths = [1.5, 1.5, 2.0, 2.0, 2.0, 1.5];
% -------------------------------------------------------------

% 1. Detect and Select Serial Port
ports = serialportlist();
if isempty(ports)
    error("No serial ports detected. Please connect the STM32 via USB.");
end

fprintf("--- Available Serial Ports ---\n");
for i = 1:length(ports)
    fprintf("  [%d] %s\n", i, ports(i));
end
port_choice = input("\nSelect port index or name (e.g., 1 or COM15): ", 's');
port_choice = strtrim(port_choice);
port_idx = str2double(port_choice);

if ~isnan(port_idx) && port_idx >= 1 && port_idx <= length(ports)
    port_name = ports(port_idx);
else
    % Check if they typed the actual port name (e.g. COM15)
    found_idx = find(strcmpi(ports, port_choice), 1);
    if ~isempty(found_idx)
        port_name = ports(found_idx);
    else
        error("Port '%s' not found in available ports list.", port_choice);
    end
end

try
    s = serialport(port_name, 115200, "Timeout", 1.0);
    configureTerminator(s, "LF");
    fprintf("Connected to %s successfully!\n", port_name);
catch e
    error("Failed to connect to %s: %s", port_name, e.message);
end

% Keep-alive timer
start_positions_fb = zeros(1, 6);

% Flush any boot/reset garbage from the serial port
flush(s);

% Sync physical positions
fprintf("\nSynchronizing physical positions (sending RT commands)...\n");
synced = false;
for k = 1:100
    % Send a RT command to query actual positions without moving
    cmd = pack_rt_command();
    write(s, cmd, "uint8");
    pause(0.05);
    
    raw = get_latest_feedback_frame(s);
    if ~isempty(raw)
        % Unpack positions manually to prevent any typecast row/col shape issues
        pos_mdeg = zeros(1, 6);
        for joint_i = 0:5
            b_off = 3 + joint_i * 4;
            val = double(raw(b_off)) + double(raw(b_off+1))*256 + ...
                  double(raw(b_off+2))*65536 + double(raw(b_off+3))*16777216;
            if val >= 2147483648, val = val - 4294967296; end
            pos_mdeg(joint_i + 1) = val;
        end
        start_positions_fb = pos_mdeg / 1000.0;
        synced = true;
        break;
    end
end
if ~synced
    warning("Could not sync initial physical positions. Using defaults.");
else
    % Warmup phase: send a burst of RT commands so STM32 completes comms_ok self-sync
    fprintf("Warmup and alignment in progress...\n");
    for k = 1:15
        cmd = pack_rt_command();
        write(s, cmd, "uint8");
        pause(0.05);
        
        raw = get_latest_feedback_frame(s);
        if ~isempty(raw)
            pos_mdeg = zeros(1, 6);
            for joint_i = 0:5
                b_off = 3 + joint_i * 4;
                val = double(raw(b_off)) + double(raw(b_off+1))*256 + ...
                      double(raw(b_off+2))*65536 + double(raw(b_off+3))*16777216;
                if val >= 2147483648, val = val - 4294967296; end
                pos_mdeg(joint_i + 1) = val;
            end
            start_positions_fb = pos_mdeg / 1000.0;
        end
    end
end

fprintf("Initial positions synced:\n");
for idx = 1:6
    fprintf("  %s: %.2f°\n", joint_names{idx}, start_positions_fb(idx));
end

% Main tuning loop
tuning = true;
while tuning
    fprintf("\n=== Joint Selection ===\n");
    for idx = 1:6
        fprintf("  [%d] %s (Current: %.2f°)\n", idx, joint_names{idx}, start_positions_fb(idx));
    end
    fprintf("  [7] Exit tuning\n");
    choice = input("Select choice (1-7): ");
    
    if choice == 7
        tuning = false;
        break;
    end
    
    if choice < 1 || choice > 6
        fprintf("Invalid selection.\n");
        continue;
    end
    
    j_idx = choice;
    j_name = joint_names{j_idx};
    
    % Get step parameters
    step_amp = input(sprintf("Step amplitude in degrees [Default: %.1f]: ", default_step_amps(j_idx)));
    if isempty(step_amp), step_amp = default_step_amps(j_idx); end
    
    bw = input(sprintf("Target Bandwidth (rad/s) [Default: %.2f]: ", default_bandwidths(j_idx)));
    if isempty(bw), bw = default_bandwidths(j_idx); end
    
    % Step Response Test
    fprintf("\nMoving %s to start position: %.1f°...\n", j_name, start_positions(j_idx));
    move_arm(s, j_idx, start_positions(j_idx), start_positions_fb);
    pause(2.0); % Settle
    
    fprintf("Running Step Response Test (Step Amplitude: %.1f°)...\n", step_amp);
    [t, u, y] = run_step_test(s, j_idx, start_positions(j_idx), step_amp, start_positions_fb);
    
    % Plot raw response
    figure('Name', sprintf('%s Step Response', j_name));
    plot(t, u, 'r--', 'LineWidth', 1.5); hold on;
    plot(t, y, 'b-', 'LineWidth', 1.5);
    xlabel('Time (s)'); ylabel('Angle (deg)');
    legend('Target', 'Actual'); title(sprintf('%s Step Response', j_name)); grid on;
    
    % System Identification and Tuning
    try
        Ts = 0.02; % 50Hz
        % Normalize step response to start at 0
        y_norm = y - y(1);
        u_norm = ones(size(t)) * step_amp;
        
        % Check if System Identification and Control Toolboxes are available
        has_toolboxes = license('test', 'Identification_Toolbox') && ...
                        license('test', 'Control_Toolbox') && ...
                        ~isempty(which('iddata')) && ~isempty(which('tfest'));
        
        if has_toolboxes
            try
                fprintf("\nPerforming System Identification using Toolboxes...\n");
                data = iddata(y_norm, u_norm, Ts);
                tf_model = tfest(data, 2, 0); % Estimate 2nd-order transfer function
                
                fprintf("Tuning PID gains...\n");
                opts = pidtuneOptions('PhaseMargin', 50, 'DesignFocus', 'reference-tracking');
                C = pidtune(tf_model, 'PID', bw, opts);
            catch toolbox_err
                fprintf("Toolbox execution failed: %s. Falling back to time-domain heuristic...\n", toolbox_err.message);
                has_toolboxes = false;
            end
        end
        
        if ~has_toolboxes
            fprintf("\nUsing time-domain FOPDT heuristic for PID design (No Toolboxes Required)...\n");
            
            % 1. Filter response to smooth out encoder quantization/noise
            y_filtered = movmean(y_norm, 5);
            
            % 2. Find steady-state gain (K)
            n_samples = length(t);
            end_idx = max(1, round(0.8 * n_samples));
            y_final = mean(y_filtered(end_idx:end));
            K_gain = y_final / step_amp;
            if abs(K_gain) < 1e-3, K_gain = sign(K_gain) * 1e-3; end
            
            % 3. Find Dead Time (theta) - time to reach 2% of step response
            thresh_2 = 0.02 * y_final;
            t_2 = t(find(y_filtered >= thresh_2, 1));
            if isempty(t_2)
                theta = 0.04; % safe fallback
            else
                theta = max(0.02, t_2);
            end
            
            % 4. Find Time Constant (tau) - time to reach 63.2% of response minus dead time
            thresh_63 = 0.632 * y_final;
            t_63 = t(find(y_filtered >= thresh_63, 1));
            if isempty(t_63)
                tau = 0.15; % safe fallback
            else
                tau = max(0.02, t_63 - theta);
            end
            
            fprintf("  Identified FOPDT Model:\n");
            fprintf("    Gain (K)           = %.4f\n", K_gain);
            fprintf("    Dead Time (theta)  = %.4f s\n", theta);
            fprintf("    Time Constant (tau)= %.4f s\n", tau);
            
            % 5. Apply Cohen-Coon Tuning Rules for PID
            r = theta / tau;
            Kp_tuned = (tau / (K_gain * theta)) * (4/3 + r/4);
            Ti = theta * ((32 + 6*r) / (13 + 8*r));
            Td = theta * (4 / (11 + 2*r));
            
            Ki_tuned = Kp_tuned / Ti;
            Kd_tuned = Kp_tuned * Td;
            
            % Wrap into a struct to match the C.Kp structure
            C = struct();
            C.Kp = max(0.05, min(8.0, Kp_tuned));
            C.Ki = max(0.0, min(10.0, Ki_tuned));
            C.Kd = max(0.0, min(1.0, Kd_tuned));
        end
        
        fprintf("\nCalculated PID Parameters:\n");
        fprintf("  Kp = %.4f\n", C.Kp);
        fprintf("  Ki = %.4f\n", C.Ki);
        fprintf("  Kd = %.4f\n", C.Kd);
        
        upload = input("Upload tuned gains to robot arm? (y/n): ", 's');
        if lower(upload) == 'y'
            cmd = pack_gains_command(j_idx - 1, C.Kp, C.Ki, C.Kd);
            write(s, cmd, "uint8");
            pause(0.1);
            fprintf("Gains uploaded successfully!\n");
            
            % Re-test with new gains
            verify = input("Verify new gains? (y/n): ", 's');
            if lower(verify) == 'y'
                fprintf("\nMoving %s back to start position...\n", j_name);
                move_arm(s, j_idx, start_positions(j_idx), start_positions_fb);
                pause(2.0);
                
                fprintf("Running Verification Test...\n");
                [t_new, u_new, y_new] = run_step_test(s, j_idx, start_positions(j_idx), step_amp, start_positions_fb);
                
                figure('Name', sprintf('%s - Tuned PID Comparison', j_name));
                plot(t, u, 'k:', 'LineWidth', 1.2); hold on;
                plot(t, y, 'r-', 'LineWidth', 1.5);
                plot(t_new, y_new, 'g-', 'LineWidth', 1.5);
                xlabel('Time (s)'); ylabel('Angle (deg)');
                legend('Target', 'Before Tuning', 'After Tuning');
                title(sprintf('%s - PID Tuning Comparison', j_name)); grid on;
            end
        end
    catch e
        fprintf("PID design failed: %s\nCheck if System Identification Toolbox is installed.\n", e.message);
    end
end

clear s;
fprintf("\nTuning session ended. Serial port closed.\n");

% =============================================================================
%  HELPER FUNCTIONS
% =============================================================================

function move_arm(s, active_joint, target_angle, start_fb)
    % Command arm to target while keeping others at start positions
    cmd_angles = start_fb;
    cmd_angles(active_joint) = target_angle;
    
    % Send setpoint frames at 20Hz for 1 second
    for idx = 1:20
        cmd = pack_setpoint_command(cmd_angles(1), cmd_angles(2), cmd_angles(3), ...
                                   cmd_angles(4), cmd_angles(5), cmd_angles(6));
        write(s, cmd, "uint8");
        pause(0.05);
    end
end

function [t, u, y] = run_step_test(s, active_joint, start_angle, step_amp, start_fb)
    duration = 3.0; % 3 seconds step test
    num_samples = int32(duration / 0.02);
    
    t = (0:double(num_samples-1))' * 0.02;
    u = zeros(double(num_samples), 1);
    y = zeros(double(num_samples), 1);
    
    % Target vectors
    cmd_angles_start = start_fb;
    cmd_angles_start(active_joint) = start_angle;
    
    cmd_angles_step = start_fb;
    cmd_angles_step(active_joint) = start_angle + step_amp;
    
    flush(s);
    
    for idx = 1:num_samples
        if idx < 10
            % Keep pre-step
            cmd = pack_setpoint_command(cmd_angles_start(1), cmd_angles_start(2), cmd_angles_start(3), ...
                                       cmd_angles_start(4), cmd_angles_start(5), cmd_angles_start(6));
            u(idx) = start_angle;
        else
            % Apply step
            cmd = pack_setpoint_command(cmd_angles_step(1), cmd_angles_step(2), cmd_angles_step(3), ...
                                       cmd_angles_step(4), cmd_angles_step(5), cmd_angles_step(6));
            u(idx) = start_angle + step_amp;
        end
        
        write(s, cmd, "uint8");
        
        % Read feedback frame
        actual_pos = start_angle;
        timeout_start = tic;
        raw = [];
        while isempty(raw) && toc(timeout_start) < 0.05
            raw = get_latest_feedback_frame(s);
            if isempty(raw)
                pause(0.002);
            end
        end
        
        if ~isempty(raw)
            % Unpack positions manually to prevent any typecast row/col shape issues
            pos_mdeg = zeros(1, 6);
            for joint_i = 0:5
                b_off = 3 + joint_i * 4;
                val = double(raw(b_off)) + double(raw(b_off+1))*256 + ...
                      double(raw(b_off+2))*65536 + double(raw(b_off+3))*16777216;
                if val >= 2147483648, val = val - 4294967296; end
                pos_mdeg(joint_i + 1) = val;
            end
            actual_pos = pos_mdeg(active_joint) / 1000.0;
        end
        y(idx) = actual_pos;
        pause(0.02);
    end
end

function crc = crc16_ccitt(data)
    crc = uint16(65535);
    for i = 1:length(data)
        crc = bitxor(crc, bitshift(uint16(data(i)), 8));
        for b = 1:8
            if bitand(crc, uint16(32768))
                crc = bitxor(bitand(bitshift(crc, 1), uint16(65535)), uint16(4129));
            else
                crc = bitand(bitshift(crc, 1), uint16(65535));
            end
        end
    end
    crc = double(crc);
end

function cmd = pack_gains_command(joint_idx, kp, ki, kd)
    header = [char('K'), char('T')];
    
    % Scale by 1000 to match firmware int32 expectation
    m_cmd = zeros(1, 6, 'int32');
    m_cmd(1) = int32(joint_idx);
    m_cmd(2) = int32(kp * 1000);
    m_cmd(3) = int32(ki * 1000);
    m_cmd(4) = int32(kd * 1000);
    
    flags = uint8(0);
    version = uint8(1);
    
    % Pack payload
    payload = [uint8(header), typecast(m_cmd, 'uint8'), flags, version];
    crc = crc16_ccitt(payload);
    
    crc_bytes = typecast(uint16(crc), 'uint8');
    cmd = [payload, crc_bytes, uint8(char(newline))];
end

function cmd = pack_setpoint_command(m1, m2, m3, pitch, roll, z)
    header = [char('S'), char('T')];
    
    m_cmd = zeros(1, 6, 'int32');
    m_cmd(1) = int32(m1 * 1000);
    m_cmd(2) = int32(m2 * 1000);
    m_cmd(3) = int32(m3 * 1000);
    m_cmd(4) = int32(pitch * 1000);
    m_cmd(5) = int32(roll * 1000);
    m_cmd(6) = int32(z * 1000);
    
    flags = uint8(0);
    version = uint8(1);
    
    payload = [uint8(header), typecast(m_cmd, 'uint8'), flags, version];
    crc = crc16_ccitt(payload);
    
    crc_bytes = typecast(uint16(crc), 'uint8');
    cmd = [payload, crc_bytes, uint8(char(newline))];
end

function cmd = pack_rt_command()
    header = [char('R'), char('T')];
    
    m_cmd = zeros(1, 6, 'int32');
    flags = uint8(0);
    version = uint8(1);
    
    payload = [uint8(header), typecast(m_cmd, 'uint8'), flags, version];
    crc = crc16_ccitt(payload);
    
    crc_bytes = typecast(uint16(crc), 'uint8');
    cmd = [payload, crc_bytes, uint8(char(newline))];
end

function frame = get_latest_feedback_frame(s)
    FB_SIZE = 54;
    frame = [];
    in_waiting = s.NumBytesAvailable;
    if in_waiting < FB_SIZE
        return;
    end
    
    data = read(s, in_waiting, "uint8");
    len = length(data);
    
    % Search backwards from the end of the buffer for the 'FB' header
    for i = (len - FB_SIZE + 1):-1:1
        if data(i) == uint8('F') && data(i+1) == uint8('B')
            candidate = data(i : i + FB_SIZE - 1);
            
            % Verify the CRC of the candidate frame
            expected_cs = crc16_ccitt(candidate(1:52));
            
            % Unpack the CRC manually from bytes 53 & 54 (little-endian)
            unpacked_cs = double(candidate(53)) + double(candidate(54)) * 256;
            
            if expected_cs == unpacked_cs
                frame = candidate;
                return;
            end
        end
    end
end
