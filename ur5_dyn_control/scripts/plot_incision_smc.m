function R = plot_incision_smc(varargin)
%% plot_incision_smc.m
% Graficas de una corrida de INCISION del SMC (Gazebo o UR5e real), a partir
% del CSV unificado de ur5_dyn_control (~/.ros/ur5_dyn_control/smc_<n>.csv).
%
% Uso:
%   plot_incision_smc                              % el smc_*.csv mas reciente
%   plot_incision_smc('Fuente', 'sim')             % la simulacion (Gazebo) mas reciente
%   plot_incision_smc('Fuente', 'real')            % la corrida del robot real mas reciente
%   plot_incision_smc('Fuente', 'real', 'Test', 1670)   % smc_1670.csv, y comprueba que es real
%   plot_incision_smc('smc_605.csv')               % se busca en ~/.ros/ur5_dyn_control
%   plot_incision_smc(..., 'Guardar', true)        % ademas guarda PNG 300 dpi + .fig
%   R = plot_incision_smc(...)                     % devuelve las metricas
%
% Para simular la incision con la configuracion del robot (B7.1, D40):
%   ros2 run ur5_identification run_incision_gazebo.py --gains-file <candidata> --test-num <n> --gui
%
% Figuras generadas:
%   Fig 1 — Trayectoria 3D del TCP: deseada vs simulada, con los puntos del
%           corte (entrada al tejido, inicio y fin del tramo a profundidad,
%           salida) y el plano de la superficie. Vista global y detalle.
%   Fig 2 — Posicion x(t), y(t), z(t): deseada vs simulada
%   Fig 3 — Errores del TCP: posicion y angulo de orientacion (theta_err)
%   Fig 4 — Seguimiento articular: q_j frente a su referencia, junta por junta
%   Fig 5 — Error articular q_j - q_j,des, junta por junta
%   Fig 6 — Torques articulares comandados, con el tope del nodo si se acerca
%   Fig 7 — Superficies deslizantes s_j = de_j + lambda_j e_j, con la capa
%           limite +-phi_j (dentro de ella la ley no conmuta)
%
% En la consola, ademas, una tabla por junta en el corte: error maximo y RMS,
% par maximo y RMS, saturacion, variacion total del par, RMS de s y fraccion
% del tiempo dentro de la capa limite. lambda, phi y el tope de par se leen del
% .params.yaml que el nodo deja junto al CSV (los EFECTIVOS de la corrida).
%
% De donde sale cada cosa: TODO del CSV del nodo, sin recalcular nada. El CSV
% trae la posicion del TCP (x, y, z y sus _des) y, de la orientacion, solo el
% angulo del error theta_err = ||log(R_des' R)||: por eso no hay grafica de
% roll/pitch/yaw.
%
% Opciones (nombre, valor):
%   'Fuente'      ''        'sim' (Gazebo) o 'real' (UR5e): sin CSV ni 'Test', la
%                           corrida mas reciente de esa fuente; con ellos, se
%                           comprueba que la corrida sea de esa fuente
%   'Test'        []        numero de la corrida: smc_<Test>.csv
%   'SurfaceZ'    0.03      [m] superficie del tejido (incision.surface_z)
%   'Guardar'     false     PNG 300 dpi + .fig en <carpeta del CSV>/plots/smc_<n>/
%   'Carpeta'     ''        otra carpeta para 'Guardar'
%   'Visible'     true
%
% Notas de interpretacion:
%   - El tiempo es relativo al inicio de TRACK: se ve la RAMPA previa (tiempos
%     negativos) y 1 s de HOLD_END.
%   - La franja sombreada es el CORTE: la punta a la profundidad de corte (z_des
%     en su minimo). Mismo criterio que analyze_smc.py, asi que el RMSE de TCP
%     que se imprime es comparable con el suyo.
%   - En Gazebo, wrist_3 esta congelada por el artefacto b*dt/I (docs/05_smc.md
%     §7.5). Si la trayectoria la mueve, su error y el giro de la hoja sobre su
%     eje son del simulador, no del controlador; las figuras lo avisan solo en
%     ese caso. En la incision de B7.1 su referencia es constante y no influye.
%   - El torque es el COMANDADO. En Gazebo incluye la gravedad; en el robot real
%     no (compuerta G3: la compensa el propio robot).
%   - En Gazebo no hay tejido ni fuerza de corte: la hoja recorre el plano de
%     corte sin tocar nada (docs/07_gain_tuning.md §5.8.4).

% ═══════════════════════════════════════════════════════════════════════
%  OPCIONES Y DATOS
% ═══════════════════════════════════════════════════════════════════════
p = inputParser;
% El CSV es opcional y va primero; si su "valor" es el nombre de una opcion
% ('Fuente', ...), no es un CSV: sin esto, inputParser lo tomaria como la ruta.
opciones = {'Fuente', 'Test', 'SurfaceZ', 'Guardar', 'Carpeta', 'Visible'};
p.addOptional('csv', '', @(s) (ischar(s) || isstring(s)) && ~any(strcmpi(char(s), opciones)));
p.addParameter('Fuente', '', @(s) any(strcmpi(char(s), {'', 'sim', 'real'})));
p.addParameter('Test', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x)));
p.addParameter('SurfaceZ', 0.03, @(x) isnumeric(x) && isscalar(x));
p.addParameter('Guardar', false, @(x) islogical(x) || isnumeric(x));
p.addParameter('Carpeta', '', @(s) ischar(s) || isstring(s));
p.addParameter('Visible', true, @(x) islogical(x) || isnumeric(x));
p.parse(varargin{:});
op = p.Results;
fuentePedida = lower(char(op.Fuente));

dataDir = fullfile(getenv('HOME'), '.ros', 'ur5_dyn_control');
csv = char(op.csv);
if ~isempty(op.Test)
    if ~isempty(csv)
        error('Indique el CSV o ''Test'', no los dos.');
    end
    csv = sprintf('smc_%d.csv', op.Test);
end
if isempty(csv)
    % La mas reciente (de la fuente pedida, si se pidio una). Las corridas
    % vacias apartadas (*.stub.csv) no cuentan.
    L = dir(fullfile(dataDir, 'smc_*.csv'));
    L = L(~contains({L.name}, '.stub.'));
    [~, ord] = sort([L.datenum], 'descend');
    L = L(ord);
    for k = 1:numel(L)
        c = fullfile(L(k).folder, L(k).name);
        if isempty(fuentePedida) || esSimulacion(c) == strcmp(fuentePedida, 'sim')
            csv = c;
            break;
        end
    end
    if isempty(csv)
        error('No hay ningun smc_*.csv%s en %s', ...
              ternario(isempty(fuentePedida), '', [' de la fuente ''' fuentePedida '''']), dataDir);
    end
elseif ~isfile(csv) && isfile(fullfile(dataDir, csv))
    csv = fullfile(dataDir, csv);
end
if ~isfile(csv)
    error('No existe el CSV: %s', csv);
end

meta = leerMeta(csv);
fprintf('\n=== %s  (test %s, git %s) ===\n', csv, meta.test_num, meta.git_sha);

opts = detectImportOptions(csv, 'CommentStyle', '#', 'Delimiter', ',');
opts = setvartype(opts, 'state', 'string');
T = readtable(csv, opts);

st = string(T.state);
iTrack = find(siguiendo(st));
if isempty(iTrack)
    error('El CSV no tiene fase de seguimiento (TRACK): %s', csv);
end
tAll = T.t_sim - T.t_sim(iTrack(1));
i0 = min([find(st == "RAMP", 1, 'first'); iTrack(1)]);
iEnd = find(tAll <= tAll(iTrack(end)) + 1.0, 1, 'last');
keep = (i0:iEnd)';
if any(st(keep) == "SAFE_HOLD")
    warning('La corrida entro en SAFE_HOLD (t = %.2f s): revisa el log del watchdog.', ...
            tAll(keep(find(st(keep) == "SAFE_HOLD", 1))));
end

t   = tAll(keep);
st  = st(keep);
Q   = T{keep, nombres('q%d')};
Qd  = T{keep, nombres('q%d_des')};
TAU = T{keep, nombres('tau%d')};
SAT = T{keep, nombres('tau%d_sat')};
S   = T{keep, nombres('s%d')};
P   = T{keep, {'x', 'y', 'z'}};
Pd  = T{keep, {'x_des', 'y_des', 'z_des'}};
thCsv = T.theta_err(keep);
esSim = T.t_sim(1) < 1e6;     % Gazebo empieza en ~0; el real en tiempo de pared
if ~isempty(fuentePedida) && esSim ~= strcmp(fuentePedida, 'sim')
    error('smc_%s es de %s, pero se pidio ''Fuente'' = ''%s''.', meta.test_num, ...
          ternario(esSim, 'Gazebo', 'el robot real'), fuentePedida);
end

% Ganancias y tope de par EFECTIVOS de la corrida (el .params.yaml del nodo).
prm = leerParams(regexprep(csv, '\.csv$', '.params.yaml'));
if isempty(prm.phi_joint)
    warning('Sin phi_joint en el .params.yaml: las superficies se grafican sin la capa limite.');
end

n = numel(t);
thDeg = rad2deg(thCsv);                        % error de orientacion del TCP [deg]
% El artefacto de wrist_3 en Gazebo solo importa si su referencia se mueve.
artefactoW3 = esSim && (max(Qd(:, 6)) - min(Qd(:, 6))) > 1e-3;

% ═══════════════════════════════════════════════════════════════════════
%  PUNTOS DEL CORTE
% ═══════════════════════════════════════════════════════════════════════
inT  = siguiendo(st);
zd   = Pd(:, 3);
zmin = min(zd(inT));
esIncision = zmin < op.SurfaceZ;
kT0 = find(inT, 1, 'first');
if esIncision
    aProf = inT & zd <= zmin + 1e-4;           % punta a la profundidad de corte
    kc0 = find(aProf, 1, 'first');   kc1 = find(aProf, 1, 'last');
    enTej = inT & zd < op.SurfaceZ;            % punta dentro del tejido
    ke0 = find(enTej, 1, 'first');   ke1 = find(enTej, 1, 'last');
    tc = [t(kc0), t(kc1)];
else
    warning(['La punta nunca baja de SurfaceZ = %.3f m: no parece una incision ' ...
             '(¿un barrido articular?). Se grafica sin marcar el corte.'], op.SurfaceZ);
    kc0 = []; kc1 = []; ke0 = []; ke1 = []; tc = [];
end

% ═══════════════════════════════════════════════════════════════════════
%  METRICAS (en el corte)
% ═══════════════════════════════════════════════════════════════════════
eP = (P - Pd) * 1e3;                           % [mm]
R = struct('csv', csv, 'test', meta.test_num, 'simulacion', esSim, 'corte_s', tc);
if esIncision
    m = kc0:kc1;
    R.tcp_rmse_mm   = sqrt(mean(sum(eP(m, :).^2, 2)));
    R.tcp_max_mm    = max(vecnorm(eP(m, :), 2, 2));
    R.prof_rmse_mm  = sqrt(mean(eP(m, 3).^2));
    R.theta_rms_deg = sqrt(mean(thDeg(m).^2));
    R.theta_max_deg = max(thDeg(m));
    R.rmse_q_rad    = sqrt(mean((Q(m, :) - Qd(m, :)).^2, 1));
    R.tau_max_Nm    = max(abs(TAU(m, :)), [], 1);
    fprintf('Corte: %.2f .. %.2f s de TRACK\n', tc);
    fprintf('  TCP           RMSE %.3f mm   max %.3f mm\n', R.tcp_rmse_mm, R.tcp_max_mm);
    fprintf('  profundidad   RMSE %.3f mm\n', R.prof_rmse_mm);
    fprintf('  orientacion (theta_err)   RMS %.3f deg   max %.3f deg%s\n', ...
            R.theta_rms_deg, R.theta_max_deg, ...
            ternario(artefactoW3, '  (incluye el giro de wrist_3, congelada en Gazebo)', ''));
end
R.n_saturados = sum(SAT(inT, :), 1);
if any(R.n_saturados)
    fprintf('  ciclos con el par saturado por junta: %s\n', mat2str(R.n_saturados));
end

% Tabla por junta: en el corte si es una incision; si no, en todo el seguimiento.
if esIncision, mJ = (kc0:kc1)'; else, mJ = find(inT); end
E = Q - Qd;
jnPlano = {'shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3'};
eMax  = 1e3 * max(abs(E(mJ, :)), [], 1);
eRms  = 1e3 * sqrt(mean(E(mJ, :).^2, 1));
tMax  = max(abs(TAU(mJ, :)), [], 1);
tRms  = sqrt(mean(TAU(mJ, :).^2, 1));
satP  = 100 * mean(SAT(mJ, :) > 0, 1);
tv    = sum(abs(diff(TAU(mJ, :), 1, 1)), 1);
sRms  = sqrt(mean(S(mJ, :).^2, 1));
if numel(prm.phi_joint) == 6
    enCapa = 100 * mean(abs(S(mJ, :)) <= prm.phi_joint(:).', 1);
else
    enCapa = nan(1, 6);
end
R.articular = table(eMax(:), eRms(:), tMax(:), tRms(:), satP(:), tv(:), sRms(:), enCapa(:), ...
    'RowNames', jnPlano, 'VariableNames', {'e_max_mrad', 'e_rms_mrad', 'tau_max_Nm', ...
    'tau_rms_Nm', 'sat_pct', 'TV_tau_Nm', 's_rms_rad_s', 'en_capa_pct'});
fprintf('\nPor junta, %s:\n', ternario(esIncision, 'en el corte', 'en todo el seguimiento'));
fprintf('  %-14s %10s %10s %11s %11s %7s %10s %10s %9s\n', 'junta', 'e_max', 'e_RMS', ...
        'max|tau|', 'tau_RMS', 'sat', 'TV(tau)', 's_RMS', 'en capa');
fprintf('  %-14s %10s %10s %11s %11s %7s %10s %10s %9s\n', '', '[mrad]', '[mrad]', ...
        '[N·m]', '[N·m]', '[%]', '[N·m]', '[rad/s]', '[%]');
for j = 1:6
    fprintf('  %-14s %10.3f %10.3f %11.3f %11.3f %7.2f %10.1f %10.4f %9.1f\n', jnPlano{j}, ...
            eMax(j), eRms(j), tMax(j), tRms(j), satP(j), tv(j), sRms(j), enCapa(j));
end
if artefactoW3
    fprintf('  (wrist_3: en Gazebo la congela el artefacto b·dt/I; su error es del simulador)\n');
end

% ═══════════════════════════════════════════════════════════════════════
%  FIGURAS
% ═══════════════════════════════════════════════════════════════════════
cDes = [0 0 0];  cSim = [0 0.447 0.741];  cErr = lines(6);
vis = ternario(op.Visible, 'on', 'off');
fuente = ternario(esSim, 'Gazebo', 'UR5e real');
titulo = sprintf('SMC · smc\\_%s · %s', meta.test_num, fuente);
nota = 'franja: corte (punta a la profundidad de corte) · t = 0: inicio de TRACK';
figs = gobjects(0);  nomFig = {};

% ── Fig 1: trayectoria 3D ──────────────────────────────────────────────
f = figure('Name', 'Trayectoria 3D', 'Color', 'w', 'Visible', vis, ...
           'Position', [60 60 1400 600]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for vista = 1:2
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
    if vista == 1
        s = 1;  u = 'm';  sel = true(n, 1);
    else
        s = 1e3;  u = 'mm';
        sel = inT & zd < op.SurfaceZ + 0.02;   % el corte y 2 cm por encima
        if ~any(sel), sel = inT; end
    end
    plot3(ax, s*Pd(sel,1), s*Pd(sel,2), s*Pd(sel,3), '--', 'Color', cDes, ...
          'LineWidth', 1.3, 'DisplayName', 'deseada');
    plot3(ax, s*P(sel,1), s*P(sel,2), s*P(sel,3), '-', 'Color', cSim, ...
          'LineWidth', 1.3, 'DisplayName', ternario(esSim, 'simulada', 'medida'));
    if esIncision
        plano(ax, s*Pd(ke0:ke1, :), s*op.SurfaceZ, s*0.02);
        % Color FIJO por tipo de punto: el panel de detalle no lleva leyenda y
        % tiene que leerse con la del panel global.
        mk = {kT0, 'o', 'inicio de TRACK',   [0.93 0.69 0.13];
              ke0, 'v', 'entrada al tejido', [0.49 0.18 0.56];
              kc0, '>', 'inicio del corte',  [0.47 0.67 0.19];
              kc1, 's', 'fin del corte',     [0.30 0.75 0.93];
              ke1, '^', 'salida del tejido', [0.85 0.10 0.55]};
        if vista == 2, mk(1, :) = []; end
        for j = 1:size(mk, 1)
            kk = mk{j, 1};
            plot3(ax, s*Pd(kk,1), s*Pd(kk,2), s*Pd(kk,3), mk{j, 2}, ...
                  'MarkerSize', 9, 'MarkerFaceColor', mk{j, 4}, ...
                  'MarkerEdgeColor', 'k', 'DisplayName', mk{j, 3});
        end
    end
    xlabel(ax, ['x [' u ']']);  ylabel(ax, ['y [' u ']']);  zlabel(ax, ['z [' u ']']);
    view(ax, -35, 25);
    if vista == 1
        axis(ax, 'equal');  title(ax, 'Trayectoria del TCP (punta de la hoja)');
        legend(ax, 'Location', 'northeastoutside');
    else
        title(ax, 'Detalle del corte (ejes sin escalar por igual)');
    end
end
title(tl, titulo, 'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '01_trayectoria_3d';

% ── Fig 2: x, y, z ─────────────────────────────────────────────────────
f = figure('Name', 'Posicion', 'Color', 'w', 'Visible', vis, 'Position', [80 80 1100 800]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ejes = {'x', 'y', 'z'};
for j = 1:3
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
    sombrear(ax, tc);
    plot(ax, t, Pd(:, j), '--', 'Color', cDes, 'LineWidth', 1.3, 'DisplayName', 'deseada');
    plot(ax, t, P(:, j), '-', 'Color', cSim, 'LineWidth', 1.1, ...
         'DisplayName', ternario(esSim, 'simulada', 'medida'));
    if j == 3 && esIncision
        yline(ax, op.SurfaceZ, ':', 'superficie del tejido', 'HandleVisibility', 'off', ...
              'LabelHorizontalAlignment', 'left');
        yline(ax, zmin, ':', 'profundidad de corte', 'HandleVisibility', 'off', ...
              'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'bottom');
    end
    ylabel(ax, [ejes{j} ' [m]']);
    if j == 1, legend(ax, 'Location', 'best'); end
end
xlabel(ax, 't [s]');
title(tl, {titulo, nota}, 'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '02_posicion_xyz';

% ── Fig 3: errores del TCP ─────────────────────────────────────────────
f = figure('Name', 'Errores del TCP', 'Color', 'w', 'Visible', vis, 'Position', [120 120 1400 500]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
plot(ax, t, eP(:, 1), 'Color', cErr(1, :), 'DisplayName', 'e_x');
plot(ax, t, eP(:, 2), 'Color', cErr(2, :), 'DisplayName', 'e_y');
plot(ax, t, eP(:, 3), 'Color', cErr(3, :), 'DisplayName', 'e_z');
plot(ax, t, vecnorm(eP, 2, 2), 'k', 'LineWidth', 1.3, 'DisplayName', '||e||');
ylabel(ax, 'error de posicion del TCP [mm]');  legend(ax, 'Location', 'best');
xlabel(ax, 't [s]');
if esIncision
    title(ax, sprintf('TCP en el corte: RMSE %.3f mm, max %.3f mm', R.tcp_rmse_mm, R.tcp_max_mm));
end

ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
plot(ax, t, thDeg, 'Color', cErr(4, :), 'LineWidth', 1.2);
ylabel(ax, '\theta_{err} = ||log(R_{des}^T R)|| [deg]');
xlabel(ax, 't [s]');
title(ax, ternario(artefactoW3, ...
      'error de orientacion (incluye wrist\_3, congelada en Gazebo: 05\_smc §7.5)', ...
      'error de orientacion del TCP'));
title(tl, {titulo, nota}, 'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '03_errores_tcp';

% ── Figs 4-7: por junta ────────────────────────────────────────────────
jn = {'shoulder\_pan', 'shoulder\_lift', 'elbow', 'wrist\_1', 'wrist\_2', 'wrist\_3'};
medida = ternario(esSim, 'simulada', 'medida');
notaW3 = ternario(artefactoW3, ' · congelada por el artefacto de Gazebo', '');

% Fig 4: seguimiento articular
f = figure('Name', 'Seguimiento articular', 'Color', 'w', 'Visible', vis, ...
           'Position', [140 140 1400 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for j = 1:6
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
    plot(ax, t, Qd(:, j), '--', 'Color', cDes, 'LineWidth', 1.3, 'DisplayName', 'referencia');
    plot(ax, t, Q(:, j), '-', 'Color', cSim, 'LineWidth', 1.1, 'DisplayName', medida);
    ylabel(ax, sprintf('q_%d [rad]', j));
    title(ax, [jn{j} ternario(j == 6, notaW3, '')]);
    if j == 1, legend(ax, 'Location', 'best'); end
    if j >= 5, xlabel(ax, 't [s]'); end
end
title(tl, {titulo, 'Seguimiento articular: posicion frente a su referencia', nota}, ...
      'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '04_seguimiento_articular';

% Fig 5: error articular
f = figure('Name', 'Error articular', 'Color', 'w', 'Visible', vis, ...
           'Position', [160 160 1400 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for j = 1:6
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
    plot(ax, t, 1e3 * E(:, j), 'Color', cErr(j, :), 'LineWidth', 1.0);
    yline(ax, 0, ':', 'HandleVisibility', 'off');
    ylabel(ax, sprintf('e_%d = q_%d - q_{%d,des} [mrad]', j, j, j));
    title(ax, sprintf('%s · %s: RMS %.2f, max %.2f mrad%s', jn{j}, ...
          ternario(esIncision, 'corte', 'seguimiento'), eRms(j), eMax(j), ...
          ternario(j == 6, notaW3, '')));
    if j >= 5, xlabel(ax, 't [s]'); end
end
title(tl, {titulo, 'Error articular', nota}, 'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '05_error_articular';

% Fig 6: torques
f = figure('Name', 'Torques', 'Color', 'w', 'Visible', vis, 'Position', [180 180 1400 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for j = 1:6
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
    plot(ax, t, TAU(:, j), 'Color', cSim, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    ks = SAT(:, j) > 0;
    if any(ks)
        plot(ax, t(ks), TAU(ks, j), 'r.', 'MarkerSize', 6, 'DisplayName', 'saturado');
        legend(ax, 'Location', 'best');
    end
    tope = '';
    if numel(prm.tau_max) == 6
        % El tope solo se dibuja si el par se le acerca: si no, aplastaria la curva.
        if max(abs(TAU(:, j))) >= 0.6 * prm.tau_max(j)
            yline(ax, prm.tau_max(j), '--k', 'HandleVisibility', 'off');
            yline(ax, -prm.tau_max(j), '--k', 'HandleVisibility', 'off');
        end
        tope = sprintf(' (tope %.0f)', prm.tau_max(j));
    end
    ylabel(ax, sprintf('\\tau_%d [N·m]', j));
    title(ax, sprintf('%s · max |\\tau| = %.2f N·m%s', jn{j}, max(abs(TAU(:, j))), tope));
    if j >= 5, xlabel(ax, 't [s]'); end
end
title(tl, {titulo, ['Par COMANDADO' ternario(esSim, ' (en Gazebo incluye la gravedad)', ...
          ' (sin gravedad: la compensa el robot, G3)')], nota}, 'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '06_torques';

% Fig 7: superficies deslizantes
f = figure('Name', 'Superficies deslizantes', 'Color', 'w', 'Visible', vis, ...
           'Position', [200 200 1400 900]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for j = 1:6
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  sombrear(ax, tc);
    plot(ax, t, S(:, j), 'Color', [0.494 0.184 0.556], 'LineWidth', 1.0, 'DisplayName', 's');
    yline(ax, 0, ':', 'HandleVisibility', 'off');
    if numel(prm.phi_joint) == 6
        yline(ax, prm.phi_joint(j), '--', 'Color', [0.4 0.4 0.4], 'DisplayName', '\pm\phi (capa limite)');
        yline(ax, -prm.phi_joint(j), '--', 'Color', [0.4 0.4 0.4], 'HandleVisibility', 'off');
        sub = sprintf(' · \\phi = %.3g · %s: %.0f %% dentro', prm.phi_joint(j), ...
                      ternario(esIncision, 'corte', 'seguimiento'), enCapa(j));
    else
        sub = '';
    end
    if numel(prm.lambda) == 6
        ylabel(ax, sprintf('s_%d = de_%d + %.3g e_%d [rad/s]', j, j, prm.lambda(j), j));
    else
        ylabel(ax, sprintf('s_%d [rad/s]', j));
    end
    title(ax, [jn{j} sub ternario(j == 6, notaW3, '')]);
    if j == 1 && numel(prm.phi_joint) == 6, legend(ax, 'Location', 'best'); end
    if j >= 5, xlabel(ax, 't [s]'); end
end
title(tl, {titulo, 'Superficies deslizantes s = de + \lambda e (e = q - q_{des})', nota}, ...
      'FontWeight', 'bold');
figs(end+1) = f;  nomFig{end+1} = '07_superficies';

% ═══════════════════════════════════════════════════════════════════════
%  GUARDADO
% ═══════════════════════════════════════════════════════════════════════
if op.Guardar
    outDir = char(op.Carpeta);
    if isempty(outDir)
        outDir = fullfile(fileparts(csv), 'plots', sprintf('smc_%s', meta.test_num));
    end
    if ~isfolder(outDir), mkdir(outDir); end
    for j = 1:numel(figs)
        exportgraphics(figs(j), fullfile(outDir, [nomFig{j} '.png']), 'Resolution', 300);
        savefig(figs(j), fullfile(outDir, [nomFig{j} '.fig']));
    end
    fprintf('Figuras guardadas en %s\n', outDir);
    R.carpeta = outDir;
end
end

% ═══════════════════════════════════════════════════════════════════════
%  FUNCIONES LOCALES
% ═══════════════════════════════════════════════════════════════════════
function b = siguiendo(st)
% Fase de SEGUIMIENTO. En la incision el nodo la registra como "TRACK"; en un
% barrido articular, con la etiqueta de cada tramo ("SWEEP_0.050_POS", ...).
b = ~ismember(st, ["PRE_HOLD", "WAIT_STATE", "HOLD_START", "RAMP", ...
                   "HOLD_END", "SAFE_HOLD", "DONE"]);
end

function b = esSimulacion(csv)
% Gazebo empieza t_sim en ~0; el robot real lo registra en tiempo de pared.
% Solo lee la cabecera y la primera fila de datos.
b = false;
fid = fopen(csv, 'r');
c = onCleanup(@() fclose(fid));
cab = '';
while true
    l = fgetl(fid);
    if ~ischar(l), return; end
    if startsWith(l, '#'), continue; end
    if isempty(cab), cab = l; continue; end
    break;
end
col = find(strcmp(strsplit(cab, ','), 't_sim'), 1);
v = strsplit(l, ',');
if ~isempty(col) && numel(v) >= col
    b = str2double(v{col}) < 1e6;
end
end

function prm = leerParams(yamlFile)
% lambda, phi_joint y tau_max del .params.yaml que el nodo escribe junto al CSV
% (los EFECTIVOS). Vacios si el fichero o la clave no estan.
prm = struct('lambda', [], 'phi_joint', [], 'tau_max', []);
if ~isfile(yamlFile), return; end
for l = splitlines(string(fileread(yamlFile))).'
    tk = regexp(char(l), '^\s*(lambda|phi_joint|tau_max):\s*\[([^\]]*)\]', 'tokens', 'once');
    if ~isempty(tk)
        prm.(tk{1}) = str2double(strsplit(tk{2}, ','));
    end
end
end

function c = nombres(fmt)
c = arrayfun(@(i) sprintf(fmt, i), 1:6, 'UniformOutput', false);
end

function meta = leerMeta(csv)
% Cabecera '# clave=valor' del CSV unificado.
meta = struct('test_num', '?', 'git_sha', '?');
fid = fopen(csv, 'r');
c = onCleanup(@() fclose(fid));
while true
    l = fgetl(fid);
    if ~ischar(l) || ~startsWith(l, '#'), break; end
    kv = regexp(l, '^#\s*(\w+)=(.*)$', 'tokens', 'once');
    if ~isempty(kv), meta.(kv{1}) = strtrim(kv{2}); end
end
end

function sombrear(ax, tc)
if ~isempty(tc)
    xregion(ax, tc(1), tc(2), 'FaceColor', [0.85 0.33 0.10], 'FaceAlpha', 0.10, ...
            'HandleVisibility', 'off');
end
xline(ax, 0, ':', 'HandleVisibility', 'off');
end

function plano(ax, Pin, z, margen)
% Superficie del tejido: rectangulo en z que cubre el tramo dentro del tejido.
x = [min(Pin(:, 1)) - margen, max(Pin(:, 1)) + margen];
y = [min(Pin(:, 2)) - margen, max(Pin(:, 2)) + margen];
patch(ax, x([1 2 2 1]), y([1 1 2 2]), z * ones(1, 4), [0.80 0.60 0.45], ...
      'FaceAlpha', 0.20, 'EdgeColor', [0.6 0.4 0.3], 'DisplayName', 'superficie del tejido');
end

function v = ternario(c, a, b)
if c, v = a; else, v = b; end
end
