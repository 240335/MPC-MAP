function [new_particles] = resample_particles(particles, weights)
N    = size(particles, 1);
pos  = ((0:N-1)' + rand()) / N;
cumw = cumsum(weights(:));
cumw(end) = 1;      

new_particles = zeros(size(particles));
j = 1;
for i = 1 : N
    while pos(i) > cumw(j) && j < N
        j = j + 1;
    end
    new_particles(i, :) = particles(j, :);
end
end