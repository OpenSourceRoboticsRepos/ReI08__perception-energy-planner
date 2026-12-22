function fim_maps ()
  % FIM maps of the authors' Map.gen_pq_map (5 m/s) and, for scenario 1, the
  % velocities of doc/maps_fim_value.png; saved as CSV in PE_OUT.
  src = getenv ("PE_SRC");
  out = getenv ("PE_OUT");
  for s = 1:2
    name = {"imageMap.png", "imageMap2.png"}{s};
    spec = UAVSpecFast (12, 6);
    map = Map (250, 250, fullfile (src, "maps", name), spec);
    spec.gen_cgg ();
    x = linspace (0, 250, 250);
    [px, py] = spec.get_fp (map.map, x, x);
    vels = {[5 1 4 7 10], 5}{s};
    T = zeros (6, numel (vels), numel (spec.x_cgg));
    for k = 1:numel (vels)
      T(:,k,:) = spec.fim_terms (spec.x_cgg, spec.y_cgg, vels(k));
    end
    Z = zeros (250, 250, numel (vels));
    for i = 1:250
      for j = 1:250
        ids = spec.grid_ids (px - x(i), py - x(j));
        if (! isempty (ids))
          m = sum (T(:,:,ids), 3);
          for k = 1:numel (vels)
            Z(j,i,k) = UAVSpecFast.min_eig (m(:,k));
          end
        end
      end
    end
    for k = 1:numel (vels)
      dlmwrite (fullfile (out, sprintf ("fim_s%d_v%d.csv", s, vels(k))), Z(:,:,k), "precision", 7);
      printf ("[fim] scenario %d, %2d m/s: largest eigenvalue value %.1f\n", s, vels(k), max (max (Z(:,:,k))));
    end
  end
end
