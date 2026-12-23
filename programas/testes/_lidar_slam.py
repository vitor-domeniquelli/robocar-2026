"""Núcleo experimental de SLAM LiDAR 2D, sem controle dos atuadores.

Matching robusto contra um submapa de keyframes; o mapa só recebe scans
aceitos. Não há fechamento de loop ou correção global da trajetória.
Unidades internas: milímetros e radianos; x/y no plano do LiDAR.
Hall/BNO fornecem hipóteses para o matching, nunca substituem a geometria.
Um único Hall não informa sentido; frente/ré só são inferidas pelo LiDAR.
"""

from __future__ import annotations

from collections import defaultdict
import math
import time

import numpy as np


CELL_MM = 50
MIN_RANGE_MM = 150.0
MAX_RANGE_MM = 8_000.0
MIN_INLIERS = 35
MAX_STEP_MM = 350.0
MAX_STEP_DEG = 20.0
FREE_THRESHOLD = -2
OCCUPIED_THRESHOLD = 8


def scan_to_points(scan) -> np.ndarray:
    """Conserva todos os retornos válidos para o mapa (não reduz para ICP)."""
    raw = []
    for point in scan:
        distance, angle = float(point.distance_mm), float(point.angle_deg)
        if not (math.isfinite(distance) and math.isfinite(angle)):
            continue
        if MIN_RANGE_MM <= distance <= MAX_RANGE_MM:
            angle = math.radians(angle)
            raw.append((distance * math.sin(angle), distance * math.cos(angle)))
    return np.asarray(raw, dtype=float).reshape((-1, 2))


def _voxel(points, size, limit=None):
    """Centroides por voxel evitam favorecer a primeira amostra de uma parede."""
    points = np.asarray(points, dtype=float).reshape((-1, 2))
    if not len(points):
        return points.copy()
    cells = np.floor(points / size).astype(np.int64)
    _, inverse = np.unique(cells, axis=0, return_inverse=True)
    count = np.bincount(inverse)
    result = np.column_stack((np.bincount(inverse, weights=points[:, 0]) / count,
                              np.bincount(inverse, weights=points[:, 1]) / count))
    if limit is not None and len(result) > limit:
        result = result[np.linspace(0, len(result)-1, limit, dtype=int)]
    return result


def pose_matrix(rotation, translation):
    pose = np.eye(3)
    pose[:2, :2], pose[:2, 2] = rotation, translation
    return pose


def _pose(x=0.0, y=0.0, angle=0.0):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s, x), (s, c, y), (0.0, 0.0, 1.0)))


def _angle(pose):
    return math.atan2(pose[1, 0], pose[0, 0])


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def transform_points(points, pose):
    return np.asarray(points) @ pose[:2, :2].T + pose[:2, 2]


def _nearest(source, target):
    """Consulta vetorizada em blocos: memória limitada, NumPy é suficiente."""
    indices, distances = [], []
    for start in range(0, len(source), 96):
        delta = source[start:start+96, None, :] - target[None, :, :]
        d2 = np.einsum("ijk,ijk->ij", delta, delta)
        nearest = np.argmin(d2, axis=1)
        indices.append(nearest)
        distances.append(d2[np.arange(len(nearest)), nearest])
    return np.concatenate(indices), np.sqrt(np.concatenate(distances))


def rigid_transform(source, target, weights=None):
    """R,t para target ~= source @ R.T + t, opcionalmente ponderados."""
    if weights is None:
        weights = np.ones(len(source))
    weights = weights / np.sum(weights)
    source_center = np.sum(source * weights[:, None], axis=0)
    target_center = np.sum(target * weights[:, None], axis=0)
    covariance = (source-source_center).T @ ((target-target_center)*weights[:, None])
    u, _s, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    return rotation, target_center - source_center @ rotation.T


def _point_icp(source, target, initial, gate, iterations=7):
    estimate = initial.copy()
    for _ in range(iterations):
        transformed = transform_points(source, estimate)
        nearest, distance = _nearest(transformed, target)
        valid = distance < gate
        if valid.sum() < MIN_INLIERS:
            return None
        # Retira os 15% de maiores resíduos; Huber reduz objetos/matches ruins.
        cutoff = min(gate, float(np.quantile(distance[valid], .85)) + 1.0)
        valid &= distance <= cutoff
        if valid.sum() < 25:
            return None
        weights = np.minimum(1.0, max(15.0, gate*.15) / np.maximum(distance[valid], 1.0))
        rotation, translation = rigid_transform(transformed[valid], target[nearest[valid]], weights)
        step = pose_matrix(rotation, translation)
        estimate = step @ estimate
        if np.linalg.norm(translation) < .3 and abs(_angle(step)) < .0002:
            break
    return estimate


def _surface_normals(query, target):
    """Normais por PCA local; descarta cantos, pontos soltos e vizinhos distantes."""
    normals = np.zeros_like(query)
    valid = np.zeros(len(query), dtype=bool)
    if len(target) < 5:
        return normals, valid
    for start in range(0, len(query), 96):
        block = query[start:start+96]
        delta = block[:, None, :] - target[None, :, :]
        d2 = np.einsum("ijk,ijk->ij", delta, delta)
        closest = np.argpartition(d2, 4, axis=1)[:, :5]
        neighbors = target[closest]
        centered = neighbors - neighbors.mean(axis=1, keepdims=True)
        covariance = np.einsum("nki,nkj->nij", centered, centered) / 5
        values, vectors = np.linalg.eigh(covariance)
        good = ((values[:, 0] / np.maximum(values[:, 1], 1.0) < .20)
                & (values[:, 1] > 100)
                & (np.max(np.take_along_axis(d2, closest, axis=1), axis=1) < 260**2))
        normals[start:start+len(block)] = vectors[:, :, 0]
        valid[start:start+len(block)] = good
    return normals, valid


def _line_refine(source, target, estimate):
    """ICP ponto-linha reduz o deslizamento causado pela amostragem das paredes."""
    condition = 0.0
    for _ in range(5):
        transformed = transform_points(source, estimate)
        nearest, distances = _nearest(transformed, target)
        normals, normal_ok = _surface_normals(target[nearest], target)
        keep = normal_ok & (distances < 180)
        if keep.sum() < 25:
            return estimate, 0.0
        n = normals[keep]
        point = transformed[keep]
        residual = np.sum(n * (point-target[nearest[keep]]), axis=1)
        keep_residual = np.abs(residual) < 100
        n, point, residual = n[keep_residual], point[keep_residual], residual[keep_residual]
        if len(point) < 25:
            return estimate, 0.0
        # Normais de uma única parede (ou corredor paralelo) não observam todos
        # os movimentos: rejeitar é preferível a inventar deslocamento tangente.
        eig = np.linalg.eigvalsh(n.T @ n)
        normal_ratio = float(eig[0] / max(eig[1], 1e-9))
        # Escala a coluna angular para comparar a informação nas três dimensões.
        centered = point-estimate[:2, 2]
        lever = max(float(np.median(np.linalg.norm(centered, axis=1))), 500)
        jacobian = np.column_stack((n, (-n[:, 0]*centered[:, 1]+n[:, 1]*centered[:, 0])/lever))
        weights = np.minimum(1.0, 30.0 / np.maximum(np.abs(residual), 1))
        hessian = jacobian.T @ (weights[:, None]*jacobian)
        eig3 = np.linalg.eigvalsh(hessian)
        condition = min(normal_ratio, float(eig3[0]/max(eig3[-1], 1e-9)))
        if condition < .012:
            return estimate, condition
        step, *_ = np.linalg.lstsq(jacobian*np.sqrt(weights[:, None]),
                                 -residual*np.sqrt(weights), rcond=None)
        angle = float(step[2]/lever)
        if np.linalg.norm(step[:2]) > 100 or abs(angle) > math.radians(4):
            break
        # O incremento angular gira em torno do sensor, evitando que a condição
        # numérica dependa da distância à origem global do mapa.
        rotation = _pose(angle=angle)[:2, :2]
        estimate = pose_matrix(rotation @ estimate[:2, :2], estimate[:2, 2]+step[:2])
        if np.linalg.norm(step[:2]) < .3 and abs(angle) < .0002:
            break
    return estimate, condition


def _score(source, target, estimate, gate=250):
    _, distances = _nearest(transform_points(source, estimate), target)
    # Distâncias truncadas penalizam baixo overlap sem deixar um outlier dominar.
    return float(np.mean(np.minimum(distances, gate)**2))


def _match(source, target, initial):
    """Busca correlativa curta + ICP multiescala + refinamento ponto-linha."""
    coarse_source = _voxel(source, 140, 110)
    coarse_target = _voxel(target, 140, 600)
    if min(len(coarse_source), len(coarse_target)) < MIN_INLIERS:
        return None
    # Busca em torno da previsão, girando em torno do sensor e não da origem global.
    best, best_score = initial, float("inf")
    sensor_xy = initial[:2, 2]
    coarse_global = transform_points(coarse_source, initial)
    centered = coarse_global-sensor_xy
    for degrees in (-8, -4, 0, 4, 8):
        rotation = _pose(angle=math.radians(degrees))[:2, :2]
        rotated = centered @ rotation.T + sensor_xy
        for dx, dy in ((0, 0), (-140, 0), (140, 0), (0, -140), (0, 140)):
            shift = np.array((dx, dy))
            _, distances = _nearest(rotated+shift, coarse_target)
            score = float(np.mean(np.minimum(distances, 350)**2))
            if score < best_score:
                best_score = score
                best = pose_matrix(rotation @ initial[:2, :2], sensor_xy+shift)
    for voxel, gate, iterations, cap in ((140, 500, 7, 160), (85, 280, 6, 220), (45, 160, 5, 280)):
        current = _voxel(source, voxel, cap)
        reference = _voxel(target, voxel, 1800)
        estimate = _point_icp(current, reference, best, gate, iterations)
        if estimate is None:
            return None
        best = estimate
    fine = _voxel(source, 45, 300)
    target_fine = _voxel(target, 45, 2200)
    best, condition = _line_refine(fine, target_fine, best)
    _, distance = _nearest(transform_points(fine, best), target_fine)
    mask = distance < 160
    inliers = int(mask.sum())
    overlap = inliers/max(1, len(fine))
    # O RMSE é recalculado depois da transformação final, sem aparar o erro.
    rmse = float(np.sqrt(np.mean(distance[mask]**2))) if inliers else float("inf")
    return best, rmse, inliers, overlap, condition


def icp_current_to_previous(current, previous):
    """API anterior, para testes de transformação ponto-a-ponto sem submapa."""
    if min(len(current), len(previous)) < MIN_INLIERS:
        return None
    estimate = _point_icp(np.asarray(current), np.asarray(previous), np.eye(3), 450, 18)
    if estimate is None:
        return None
    _, distance = _nearest(transform_points(current, estimate), previous)
    mask = distance < 160
    inliers = int(mask.sum())
    if inliers < MIN_INLIERS:
        return None
    rmse = float(np.sqrt(np.mean(distance[mask]**2)))
    if (np.linalg.norm(estimate[:2, 2]) > MAX_STEP_MM or abs(_angle(estimate)) > math.radians(MAX_STEP_DEG)
            or rmse > 100):
        return None
    return estimate[:2, :2], estimate[:2, 2], rmse, inliers


def bresenham(x0, y0, x1, y1):
    dx, sx = abs(x1-x0), 1 if x0 < x1 else -1
    dy, sy = -abs(y1-y0), 1 if y0 < y1 else -1
    error = dx+dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            return
        twice = 2*error
        if twice >= dy:
            error += dy
            x0 += sx
        if twice <= dx:
            error += dx
            y0 += sy


class SlamState:
    def __init__(self):
        self.configure_fusion()
        self.reset()

    def configure_fusion(self, mm_per_pulse=17.756828042029266, bno_sign=-1,
                         forward_deg=0, lidar_x_mm=0, lidar_y_mm=0, bno_min_cal=2):
        """Extrínsecos da base em x=direita, y=frente; ângulos matemáticos CCW.

        forward_deg é a rotação CCW de +Y LiDAR até a frente da base.
        O offset é a posição do LiDAR em relação ao ponto da base medido pelo
        Hall. Isso compensa translação aparente do LiDAR durante uma curva.
        bno_min_cal é um gate de engenharia, não uma garantia de acurácia.
        """
        values = (mm_per_pulse, bno_sign, forward_deg, lidar_x_mm, lidar_y_mm)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError("Configuração de fusão deve conter valores finitos")
        if float(mm_per_pulse) <= 0 or float(bno_sign) not in (-1, 1):
            raise ValueError("mm_per_pulse deve ser positivo e bno_sign deve ser -1 ou +1")
        if int(bno_min_cal) != bno_min_cal or not 0 <= bno_min_cal <= 3:
            raise ValueError("bno_min_cal deve ser inteiro entre 0 e 3")
        self.fusion_config = dict(mm_per_pulse=float(mm_per_pulse), bno_sign=int(bno_sign),
                                  forward_deg=float(forward_deg), lidar_x_mm=float(lidar_x_mm),
                                  lidar_y_mm=float(lidar_y_mm), bno_min_cal=int(bno_min_cal))
        rotation = _pose(angle=math.radians(float(forward_deg)))[:2, :2]
        offset = np.array((float(lidar_x_mm), float(lidar_y_mm)))
        # T_LB (pose da base no LiDAR) e T_BL; o produto conjuga incrementos.
        self._lidar_to_base = pose_matrix(rotation, -rotation @ offset)
        self._base_to_lidar = np.linalg.inv(self._lidar_to_base)
        # Alterar calibração/extrínsecos exige novas referências incrementais.
        self._hall_baseline = self._bno_baseline = None
        return self.fusion_config.copy()

    def reset(self):
        self.pose = np.eye(3)
        self.previous = None
        self.current_global = np.empty((0, 2))
        self.occupancy = defaultdict(int)
        self.trajectory = [(0.0, 0.0)]
        self.keyframes = []
        self.accepted = self.rejected = 0
        self.rmse = 0.0
        self.inliers = 0
        self.overlap = self.condition = 0.0
        self.message = "Aguardando primeira varredura"
        self.quality = "aguardando"
        self._last_timestamp = None
        self._last_delta = np.eye(3)
        self._last_dt = .1
        self._failures = 0
        self._submap = np.empty((0, 2))
        self._hall_baseline = self._bno_baseline = None
        self.fusion_status = "LiDAR somente: sensores auxiliares ausentes"
        self.sensor_metrics = self._empty_sensor_metrics()

    @staticmethod
    def _empty_sensor_metrics():
        return dict(mode="lidar", status="LiDAR somente", pulses=None, heading_deg=None,
                    calibration=None, inferred_direction="desconhecido", hall_distance_mm=None,
                    bno_delta_deg=None, sensor_age_s=None, warnings=[], accepted=False,
                    hall_age_s=None, bno_age_s=None, hall_used=False, bno_used=False)

    def _prepare_sensors(self, sensors, now):
        """Valida a amostra sem avançar referências de um scan ainda não aceito."""
        metrics = self._empty_sensor_metrics()
        pending = dict(hall=None, bno=None, hall_distance=None, bno_delta=None)
        if sensors is None:
            metrics["warnings"].append("sensores auxiliares ausentes")
            self.sensor_metrics = metrics
            return pending
        if not isinstance(sensors, dict):
            metrics["warnings"].append("amostra de sensores inválida")
            self.sensor_metrics = metrics
            return pending
        try:
            if isinstance(sensors["t"], bool):
                raise ValueError
            stamp = float(sensors["t"])
            age = now-stamp
            if not math.isfinite(stamp) or not -.001 <= age <= .25:
                raise ValueError
            metrics["sensor_age_s"] = round(max(0.0, age), 6)
        except (KeyError, TypeError, ValueError, OverflowError):
            metrics["warnings"].append("amostra ausente, futura ou antiga (>250 ms)")
            self.sensor_metrics = metrics
            return pending
        def source_timestamp(key, label):
            try:
                value = sensors.get(key, stamp)
                if isinstance(value, bool):
                    raise ValueError
                source_stamp = float(value)
                age = now-source_stamp
                if not math.isfinite(source_stamp) or not -.001 <= age <= .25 or source_stamp > stamp+.001:
                    raise ValueError
                metrics[label.lower()+"_age_s"] = round(max(0., age), 6)
                return source_stamp
            except (TypeError, ValueError, OverflowError):
                metrics["warnings"].append(label + ": timestamp individual antigo/futuro/inválido")
                return None
        hall_stamp = source_timestamp("hall_t", "Hall")
        bno_stamp = source_timestamp("bno_t", "BNO")
        epoch = sensors.get("epoch")
        if not isinstance(epoch, str) or not epoch:
            metrics["warnings"].append("epoch ausente; referências não confiáveis")
            self.sensor_metrics = metrics
            return pending
        if self._last_timestamp is not None and now-self._last_timestamp > .6:
            metrics["warnings"].append("pausa no LiDAR: referências auxiliares reiniciadas")
            # Apenas prepara a âncora nova. Um scan rejeitado não a confirma.
            hall_baseline = bno_baseline = None
        else:
            hall_baseline, bno_baseline = self._hall_baseline, self._bno_baseline
        pulses, lost = sensors.get("pulses"), sensors.get("lost_events", 0)
        hall_ok = (hall_stamp is not None and sensors.get("hall_ok") is True and isinstance(pulses, int)
                   and not isinstance(pulses, bool) and 0 <= pulses <= 2**63-1
                   and isinstance(lost, int) and not isinstance(lost, bool) and 0 <= lost <= 2**63-1)
        if hall_ok:
            metrics["pulses"] = pulses
            baseline = hall_baseline
            current = dict(t=hall_stamp, epoch=epoch, pulses=pulses, lost_events=lost)
            pending["hall"] = current
            if baseline is None or epoch != baseline["epoch"]:
                metrics["warnings"].append("Hall: nova referência (sem sentido medido)")
            elif hall_stamp <= baseline["t"]:
                metrics["warnings"].append("Hall: amostra repetida/fora de ordem")
                pending["hall"] = None
            elif pulses < baseline["pulses"] or lost != baseline["lost_events"]:
                metrics["warnings"].append("Hall: contador reiniciado ou eventos perdidos; rebase")
            else:
                distance = (pulses-baseline["pulses"]) * self.fusion_config["mm_per_pulse"]
                dt = now-self._last_timestamp if self._last_timestamp is not None else 0
                if distance <= min(MAX_STEP_MM, 100+450*max(dt, 0)) + self.fusion_config["mm_per_pulse"]:
                    pending["hall_distance"] = distance
                    metrics["hall_distance_mm"] = distance
                else:
                    metrics["warnings"].append("Hall: salto incompatível; rebase")
        else:
            metrics["warnings"].append("Hall indisponível/inválido")
        heading, calibration = sensors.get("heading_deg"), sensors.get("calibration")
        try:
            if isinstance(heading, bool):
                raise ValueError
            heading = float(heading)
            cal = list(calibration)
            read_time = float(sensors.get("bno_read_s", 0.))
            bno_ok = (bno_stamp is not None and sensors.get("bno_ok") is True and math.isfinite(heading)
                      and math.isfinite(read_time) and 0 <= read_time <= .20
                      and 0 <= heading < 360 and len(cal) == 4
                      and all(isinstance(x, int) and not isinstance(x, bool) and 0 <= x <= 3 for x in cal))
        except (TypeError, ValueError, OverflowError):
            bno_ok = False
        if bno_ok:
            metrics["heading_deg"], metrics["calibration"] = heading, cal
            if min(cal) < self.fusion_config["bno_min_cal"]:
                metrics["warnings"].append("BNO: calibração insuficiente; referência suspensa")
            else:
                baseline = bno_baseline
                current = dict(t=bno_stamp, epoch=epoch, heading=heading)
                pending["bno"] = current
                if baseline is None or epoch != baseline["epoch"]:
                    metrics["warnings"].append("BNO: nova referência de heading")
                elif bno_stamp <= baseline["t"]:
                    metrics["warnings"].append("BNO: amostra repetida/fora de ordem")
                    pending["bno"] = None
                else:
                    delta = _wrap(math.radians(heading-baseline["heading"])) * self.fusion_config["bno_sign"]
                    dt = bno_stamp-baseline["t"]
                    if abs(delta) <= math.radians(min(MAX_STEP_DEG, 4+40*dt)):
                        pending["bno_delta"] = delta
                        metrics["bno_delta_deg"] = math.degrees(delta)
                    else:
                        metrics["warnings"].append("BNO: salto de heading; rebase sem integrar salto")
        else:
            metrics["warnings"].append("BNO indisponível/inválido")
        self.sensor_metrics = metrics
        return pending

    def _sensor_prediction(self, distance, angle):
        """Incremento da base com arco constante, transferido ao centro LiDAR."""
        if abs(angle) < 1e-9:
            delta = _pose(0, distance, angle)
        else:
            delta = _pose(distance*(math.cos(angle)-1)/angle,
                          distance*math.sin(angle)/angle, angle)
        return self.pose @ self._lidar_to_base @ delta @ self._base_to_lidar

    def _finish_sensor_status(self, pending, accepted, candidate=None):
        metrics = self.sensor_metrics
        hall_used = pending["hall_distance"] is not None
        bno_used = pending["bno_delta"] is not None
        if candidate is not None:
            base_delta = np.linalg.inv(self.pose @ self._lidar_to_base) @ candidate @ self._lidar_to_base
            measured = float(np.linalg.norm(base_delta[:2, 2]))
            if hall_used and abs(measured-pending["hall_distance"]) > max(70, .65*pending["hall_distance"]):
                hall_used = False
                metrics["warnings"].append("Hall divergiu do LiDAR; prior descartado")
                pending["hall_distance"] = None
            if bno_used and abs(_wrap(_angle(base_delta)-pending["bno_delta"])) > math.radians(6):
                bno_used = False
                metrics["warnings"].append("BNO divergiu do LiDAR; prior descartado")
                pending["bno_delta"] = None
            if hall_used and measured > max(12, self.fusion_config["mm_per_pulse"]*.6):
                longitudinal = float(base_delta[1, 2])
                if abs(longitudinal) > max(10, measured*.4):
                    metrics["inferred_direction"] = "frente" if longitudinal > 0 else "re"
        metrics["mode"] = "lidar+hall+bno" if hall_used and bno_used else "lidar+hall" if hall_used else "lidar+bno" if bno_used else "lidar"
        metrics["accepted"] = bool(accepted)
        metrics["hall_used"], metrics["bno_used"] = bool(hall_used and accepted), bool(bno_used and accepted)
        metrics["status"] = {"lidar": "LiDAR somente", "lidar+hall": "LiDAR + Hall",
                              "lidar+bno": "LiDAR + BNO", "lidar+hall+bno": "LiDAR + Hall + BNO"}[metrics["mode"]]
        if not accepted:
            metrics["status"] += " | scan rejeitado (sem atualizar mapa)"
        self.fusion_status = metrics["status"]
        if metrics["warnings"]:
            self.fusion_status += " | " + "; ".join(metrics["warnings"])
        if accepted:
            self._hall_baseline, self._bno_baseline = pending["hall"], pending["bno"]

    def _match_with_sensors(self, current, initial, pending, dt):
        """ICP decide a pose; sensores só adicionam sementes e desempate suave.

        Dois sentidos Hall são examinados. Se a geometria suportar soluções
        diferentes igualmente boas, rejeitamos em vez de escolher uma direção.
        Um ICP forte de LiDAR permanece válido mesmo contra um sensor ruim.
        """
        distance, turn = pending["hall_distance"], pending["bno_delta"]
        if distance is None and turn is None:
            return _match(current, self._submap, initial), False
        seeds = [initial]
        if distance is not None:
            angle = _angle(np.linalg.inv(self.pose) @ initial) if turn is None else turn
            seeds += [self._sensor_prediction(sign*distance, angle) for sign in (1, -1)]
        elif turn is not None:
            # Preserve previsão translacional; IMU não mede deslocamento.
            prediction = self._sensor_prediction(0, turn)
            prediction[:2, 2] += initial[:2, 2]-self.pose[:2, 2]
            seeds.append(prediction)
        unique = []
        for seed in seeds:
            if not any(np.linalg.norm(seed[:2, 2]-p[:2, 2]) < 25
                       and abs(_wrap(_angle(seed)-_angle(p))) < math.radians(1) for p in unique):
                unique.append(seed)
        results = []
        max_step, max_angle = min(MAX_STEP_MM, 100+450*dt), math.radians(min(MAX_STEP_DEG, 4+40*dt))
        for seed in unique:
            result = _match(current, self._submap, seed)
            if result is not None:
                results.append(result)
        if not results:
            return None, False
        def usable(result):
            candidate, rmse, inliers, overlap, condition = result
            delta = np.linalg.inv(self.pose) @ candidate
            return (inliers >= MIN_INLIERS and overlap >= .55 and rmse <= 95 and condition >= .012
                    and np.linalg.norm(delta[:2, 2]) <= max_step and abs(_angle(delta)) <= max_angle)
        valid = [result for result in results if usable(result)]
        if not valid:
            return min(results, key=lambda r: r[1]**2+160**2*(1-r[3])), False
        def raw_cost(result):
            return result[1]**2 + 160**2*(1-result[3])
        # A regularização é limitada: não mascara um resíduo/overlap ruim.
        def cost(result):
            base_delta = np.linalg.inv(self.pose @ self._lidar_to_base) @ result[0] @ self._lidar_to_base
            penalty = 0.0
            if distance is not None:
                error = abs(np.linalg.norm(base_delta[:2, 2])-distance)
                penalty += min(100.0, error**2*.02)
            if turn is not None:
                error_deg = math.degrees(_wrap(_angle(base_delta)-turn))
                penalty += min(100.0, error_deg**2*2)
            return raw_cost(result)+penalty
        ordered = sorted(valid, key=cost)
        best = ordered[0]
        if distance is not None and distance > 30:
            for other in ordered[1:]:
                separation = np.linalg.norm(best[0][:2, 2]-other[0][:2, 2])
                angle_sep = abs(_wrap(_angle(best[0])-_angle(other[0])))
                similar = abs(raw_cost(best)-raw_cost(other)) <= max(150, .10*min(raw_cost(best), raw_cost(other)))
                if similar and (separation > max(50, .6*distance) or angle_sep > math.radians(4)):
                    return best, True
        return best, False

    @property
    def xyt(self):
        return float(self.pose[0, 2]), float(self.pose[1, 2]), math.degrees(_angle(self.pose))

    def _reject(self, message):
        self.rejected += 1
        self._failures += 1
        self.quality = "perdido" if self._failures >= 5 else "rejeitado"
        self.message = ("Rastreamento perdido: retorne ao último local ou inicie NOVO MAPA. "
                        if self._failures >= 5 else "Varredura rejeitada: ") + message
        # Não avançar referência, pose, keyframes ou grade em uma rejeição.
        return False

    def _insert_keyframe(self, points):
        self.keyframes.append((self.pose.copy(), points.copy()))
        # Submapa local limitado; grade global e trajetória continuam preservadas.
        if len(self.keyframes) > 24:
            self.keyframes.pop(0)
        nearby = [frame for frame in self.keyframes
                  if np.linalg.norm(frame[0][:2, 2]-self.pose[:2, 2]) < 7000][-12:]
        self._submap = _voxel(np.concatenate([transform_points(p, pose) for pose, p in nearby]), 55, 2200)

    def _integrate(self, points):
        """Cada célula recebe no máximo um voto por scan; hit prevalece sobre free."""
        robot = np.floor(self.pose[:2, 2]/CELL_MM).astype(int)
        endpoints = np.unique(np.floor(points/CELL_MM).astype(int), axis=0)
        occupied = {tuple(cell) for cell in endpoints}
        free = set()
        for ex, ey in endpoints:
            ray = list(bresenham(int(robot[0]), int(robot[1]), int(ex), int(ey)))
            free.update(ray[:-1])
        free.difference_update(occupied)
        for cell in free:
            self.occupancy[cell] = max(-12, self.occupancy[cell]-1)
        for cell in occupied:
            self.occupancy[cell] = min(20, self.occupancy[cell]+4)

    def update(self, scan, timestamp=None, sensors=None):
        now = time.monotonic() if timestamp is None else float(timestamp)
        pending = self._prepare_sensors(sensors, now)
        def reject(message):
            self._finish_sensor_status(pending, False)
            return self._reject(message)
        if not math.isfinite(now) or (self._last_timestamp is not None and now <= self._last_timestamp):
            return reject("timestamp LiDAR inválido ou fora de ordem")
        dense = scan_to_points(scan)
        current = _voxel(dense, 45, 400)
        if len(current) < MIN_INLIERS:
            return reject("poucos retornos válidos")
        if not self.keyframes:
            # A primeira observação estabelece o referencial, sem inferir movimento.
            normals, valid = _surface_normals(current, current)
            if valid.sum() < 25:
                return reject("faltam superfícies estáticas para iniciar")
            eig = np.linalg.eigvalsh(normals[valid].T @ normals[valid])
            self.condition = float(eig[0]/max(eig[1], 1e-9))
            if self.condition < .025:
                return reject("geometria insuficiente: observe paredes em direções distintas")
            self.inliers, self.overlap = len(current), 1.0
            self._finish_sensor_status(pending, True)
            self._insert_keyframe(current)
        else:
            dt = max(.001, now-self._last_timestamp)
            initial = self.pose.copy()
            # Previsão só em fluxo contínuo; uma pausa não extrapola deslocamento.
            if dt < .6 and not self._failures:
                factor = min(dt/self._last_dt, 2.0)
                initial = self.pose @ _pose(*(self._last_delta[:2, 2]*factor),
                                             _angle(self._last_delta)*factor)
            result, ambiguous = self._match_with_sensors(current, initial, pending, dt)
            if result is None:
                return reject("baixo overlap com o submapa")
            if ambiguous:
                return reject("hipóteses frente/ré ambíguas; Hall único não informa sentido")
            candidate, self.rmse, self.inliers, self.overlap, self.condition = result
            if self.inliers < MIN_INLIERS or self.overlap < .55:
                return reject(f"overlap {self.overlap:.0%}; reduza velocidade/rotação")
            if self.rmse > 95:
                return reject(f"resíduo elevado ({self.rmse:.0f} mm)")
            if self.condition < .012:
                return reject("geometria ambígua (parede/corredor paralelo)")
            delta = np.linalg.inv(self.pose) @ candidate
            max_step = min(MAX_STEP_MM, 100+450*dt)
            max_rotation = min(MAX_STEP_DEG, 4+40*dt)
            if np.linalg.norm(delta[:2, 2]) > max_step or abs(_angle(delta)) > math.radians(max_rotation):
                return reject("salto de pose incompatível com movimento lento")
            self._finish_sensor_status(pending, True, candidate)
            self._last_delta = delta
            self._last_dt = dt
            self.pose = candidate
            last_pose = self.keyframes[-1][0]
            if (np.linalg.norm(self.pose[:2, 2]-last_pose[:2, 2]) > 120
                    or abs(_wrap(_angle(self.pose)-_angle(last_pose))) > math.radians(5)):
                self._insert_keyframe(current)
        self.previous = current
        self.current_global = transform_points(dense, self.pose)
        self._integrate(self.current_global)
        self.accepted += 1
        self._last_timestamp = now
        self._failures = 0
        self.trajectory.append(tuple(map(float, self.pose[:2, 2])))
        self.quality = "boa" if self.overlap > .8 and self.rmse < 55 else "moderada"
        self.message = f"Submapa: {len(self.keyframes)} keyframes | overlap {self.overlap:.0%}"
        return True


def self_test():
    """Verificação sintética de transformação, degenerescência e grade por scan."""
    from types import SimpleNamespace
    rng = np.random.default_rng(42)
    cloud = rng.uniform((-1500, -900), (1800, 2100), (160, 2))
    expected = _pose(80, -45, math.radians(3))
    result = icp_current_to_previous(cloud, transform_points(cloud, expected))
    assert result is not None
    rotation, translation, rmse, _ = result
    assert np.linalg.norm(translation-expected[:2, 2]) < 3 and rmse < 5
    assert abs(math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))-3) < .2
    # Sala assimétrica: paredes em direções distintas com deslocamento conhecido.
    walls = np.concatenate((np.column_stack((np.linspace(-2500, 3000, 180), np.full(180, 2200))),
                            np.column_stack((np.full(130, -2500), np.linspace(-1600, 2200, 130))),
                            np.column_stack((np.full(100, 3000), np.linspace(-600, 2200, 100)))))
    def scan(points):
        return [SimpleNamespace(distance_mm=float(np.linalg.norm(p)),
                                angle_deg=math.degrees(math.atan2(p[0], p[1]))) for p in points]
    state = SlamState()
    assert state.update(scan(walls), 1.0)
    assert state.update(scan(transform_points(walls, np.linalg.inv(expected))), 1.1)
    assert np.linalg.norm(state.pose[:2, 2]-expected[:2, 2]) < 8, state.xyt
    assert abs(_angle(state.pose)-_angle(expected)) < math.radians(.5)
    assert state.accepted == 2 and state.overlap > .9
    single_wall = np.column_stack((np.linspace(-2200, 2200, 160), np.full(160, 1800)))
    assert not SlamState().update(scan(single_wall), 1.0)
    grid = SlamState()
    grid._integrate(np.array(((75, 25), (75, 25), (175, 25), (-25, -25))))
    assert grid.occupancy[(1, 0)] == 4  # Hit não é apagado pelo raio mais longo.
    assert grid.occupancy[(3, 0)] == 4 and grid.occupancy[(-1, -1)] == 4
    assert grid.occupancy[(0, 0)] == -1  # Um único voto free por observação.
    print(f"SLAM CORE SELF-TEST OK: pose={state.xyt}, RMSE={state.rmse:.2f} mm, overlap={state.overlap:.0%}")


if __name__ == "__main__":
    self_test()
