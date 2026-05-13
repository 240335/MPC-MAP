function [public_vars] = student_workspace(read_only_vars,public_vars)
%STUDENT_WORKSPACE Summary of this function goes here

if (read_only_vars.counter == 1)
    public_vars = init_particle_filter(read_only_vars, public_vars);
    public_vars.motion_vector = [0, 0];
    public_vars.path = [];
    public_vars.estimated_pose = estimate_pose(read_only_vars, public_vars);
end

% 10. Update Kalman filter
if (read_only_vars.counter > 101)
    %[public_vars.mu, public_vars.sigma] = update_kalman_filter(read_only_vars, public_vars);

    % 13. Plan next motion command
    public_vars = plan_motion(read_only_vars, public_vars);
end

% 11. Estimate current robot position
public_vars.estimated_pose = estimate_pose(read_only_vars, public_vars); % (x,y,theta)

if read_only_vars.counter == 1
    public_vars.path = [0, 0];
end

% 9. Update particle filter
    public_vars.particles = update_particle_filter(read_only_vars, public_vars);


% My code - Assig 1
if read_only_vars.counter <= 100    % Sber 100 vzorku pro vypocet 
    public_vars.motion_vector = [0, 0];
    public_vars.pom_prom1 = true;
    public_vars.gnss_meas_vals(1, read_only_vars.counter) = read_only_vars.gnss_position(1);
    public_vars.gnss_meas_vals(2, read_only_vars.counter) = read_only_vars.gnss_position(2);
    
    for i = 1:8
        public_vars.lidar_meas_vals(i, read_only_vars.counter) = read_only_vars.lidar_distances(i);
    end  
end

if read_only_vars.counter > 100 && public_vars.pom_prom1 == true % Provedeni vypoctu a vykresleni grafu
    public_vars.pom_prom1 = false;

    for i = 1:2     % Std GNSS
        public_vars.std_gnss(1, i) = std(public_vars.gnss_meas_vals(1,:));
    end
    
    for i = 1:8     % Std
        public_vars.std_lidar(1, i) = std(public_vars.lidar_meas_vals(i,:));
    end

    public_vars.lidar_cov_mat = cov(public_vars.lidar_meas_vals');
    public_vars.gnss_cov_mat = cov(public_vars.gnss_meas_vals');
    
    % Ass 4
    public_vars.gnss_means = [0 0];
    public_vars.gnss_means(1) = mean(public_vars.gnss_meas_vals(1,:));
    public_vars.gnss_means(2) = mean(public_vars.gnss_meas_vals(2,:));
    % Ass4
end

if (read_only_vars.counter == 101)        
    public_vars.path = plan_path(read_only_vars, public_vars);
end

end

