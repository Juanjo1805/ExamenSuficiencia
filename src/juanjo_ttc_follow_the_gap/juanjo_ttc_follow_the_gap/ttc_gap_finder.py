#!/usr/bin/env python3
import math
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class FollowGapFinder(Node):
    def __init__(self):
        super().__init__('ttc_gap_finder')

        # -------- PARÁMETROS ROS (leídos desde launch) --------
        self.declare_parameter('ttc_min',           0.6)    # TTC mínimo [s]
        self.declare_parameter('fov_deg',          120.0)   # Campo de visión [°]
        self.declare_parameter('bubble_base',       0.4)   # Radio base del bubble [m]
        self.declare_parameter('bubble_vel_k',      0.4)    # Factor de velocidad para bubble
        self.declare_parameter('min_clearance',     0.10)   # Distancia mínima a pared [m]
        self.declare_parameter('smooth_alpha',      0.7)   # Suavizado: ↓ más responsivo
        self.declare_parameter('min_depth_threshold', 0.9)  # <1.2m = probable callejón
        self.declare_parameter('deadend_weight',      0.0)  # Fuerza del rechazo de callejones
        
        # 🔹 NUEVO: Ancho mínimo de gap aceptable [grados]
        self.declare_parameter('min_gap_width_deg',  6.0)  # Gaps <12° se ignoran
        self.declare_parameter('fallback_angle',      1.1)  # Giro de busqueda si no hay gap
        self.declare_parameter('target_margin_deg',   10.0) # Margen contra bordes del gap
        self.declare_parameter('corner_front_dist',   0.85) # Frente cerrado: modo esquina
        self.declare_parameter('corner_side_dist',    0.65) # Lado demasiado cerca
        self.declare_parameter('corner_hold_scans',   14)  # Mantener giro de escape
        self.declare_parameter('max_angle_step',      0.50) # Cambio máximo por scan [rad]
        self.declare_parameter('curve_side_weight',   0.30) # Peso para separarse de pared lateral
        self.declare_parameter('vehicle_width',       0.32) # Ancho aproximado del robot [m]
        self.declare_parameter('safety_margin',       0.12) # Margen extra contra obstaculos [m]
        self.declare_parameter('scan_smooth_window',  5)    # Ventana mediana impar para LiDAR
        self.declare_parameter('disparity_threshold', 0.28) # Salto de rango que marca borde [m]
        self.declare_parameter('max_target_angle',    1.25) # Angulo maximo publicable [rad]
        self.declare_parameter('front_bias_weight',   0.18) # Peso para preferir avanzar recto
        self.declare_parameter('hysteresis_weight',   0.10) # Peso contra cambios bruscos de lado
        
        # Cargar parámetros
        self.ttc_threshold      = self.get_parameter('ttc_min').value
        self.fov_default        = math.radians(self.get_parameter('fov_deg').value)
        self.fov                = self.fov_default
        self.bubble_base        = self.get_parameter('bubble_base').value
        self.bubble_vel_k       = self.get_parameter('bubble_vel_k').value
        self.min_clearance      = self.get_parameter('min_clearance').value
        self.alpha              = self.get_parameter('smooth_alpha').value
        self.min_depth_threshold = self.get_parameter('min_depth_threshold').value
        self.deadend_weight     = self.get_parameter('deadend_weight').value
        self.min_gap_width_deg  = self.get_parameter('min_gap_width_deg').value  # 🔹
        self.fallback_angle     = self.get_parameter('fallback_angle').value
        self.target_margin_deg  = self.get_parameter('target_margin_deg').value
        self.corner_front_dist  = self.get_parameter('corner_front_dist').value
        self.corner_side_dist   = self.get_parameter('corner_side_dist').value
        self.corner_hold_scans  = int(self.get_parameter('corner_hold_scans').value)
        self.max_angle_step     = abs(float(self.get_parameter('max_angle_step').value))
        self.curve_side_weight  = float(self.get_parameter('curve_side_weight').value)
        self.vehicle_width      = max(0.05, float(self.get_parameter('vehicle_width').value))
        self.safety_margin      = max(0.0, float(self.get_parameter('safety_margin').value))
        self.scan_smooth_window = max(1, int(self.get_parameter('scan_smooth_window').value))
        if self.scan_smooth_window % 2 == 0:
            self.scan_smooth_window += 1
        self.disparity_threshold = max(0.02, float(self.get_parameter('disparity_threshold').value))
        self.max_target_angle   = abs(float(self.get_parameter('max_target_angle').value))
        self.front_bias_weight  = float(self.get_parameter('front_bias_weight').value)
        self.hysteresis_weight  = float(self.get_parameter('hysteresis_weight').value)
        self.min_range          = 0.05
        
        # Estado
        self.no_gap_counter = 0
        self.search_dir     = 1.0  # 1.0 o -1.0 para búsqueda alternada
        self.vx             = 0.0
        self.prev_angle     = 0.0
        self.corner_hold    = 0
        self.corner_dir     = 0.0

        # -------- SUBS --------
        self.create_subscription(LaserScan, '/scan',     self.scan_callback, 10)
        self.create_subscription(Float32,  '/lidar/vctrl',  self.vx_callback,   10)

        # -------- PUBS --------
        self.pub_angle = self.create_publisher(Float32, '/gap_angle', 10)
        self.pub_ttc   = self.create_publisher(Float32, '/min_ttc',   10)

        self.get_logger().info(
            f"GapFinder OK | ttc_min={self.ttc_threshold} "
            f"clearance={self.min_clearance} alpha={self.alpha} "
            f"min_gap_width={self.min_gap_width_deg}°"
        )

    # -------------------------------------------------------
    def vx_callback(self, msg: Float32):
        self.vx = msg.data

    # -------------------------------------------------------
    def scan_callback(self, msg: LaserScan):
        vx = max(self.vx, 0.05)

        ranges = np.array(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        # -------- LIMPIEZA --------
        ranges = np.where(np.isfinite(ranges), ranges, msg.range_max)
        ranges = np.clip(ranges, self.min_range, msg.range_max)
        ranges = self._median_filter(ranges, self.scan_smooth_window)

        # -------- FOV --------
        fov_mask = np.abs(angles) <= self.fov
        ranges   = np.where(fov_mask, ranges, 0.0)
        corner_ranges = ranges.copy()

        # -------- DISPARITY EXTENDER --------------------------------------
        # Agranda obstaculos en bordes de profundidad. Esto evita apuntar por
        # huecos que geometricamente no alcanzan para el ancho del vehiculo.
        ranges = self._extend_disparities(ranges, msg.angle_increment, msg.range_max)

        # -------- TTC (ANTES del bubble, solo rangos válidos) --------
        safe_r      = np.where(ranges > self.min_range, ranges, np.inf)
        projections = vx * np.cos(angles)
        ttc         = np.where(projections > 0.0, safe_r / projections, np.inf)
        min_ttc     = float(np.min(ttc))

        # -------- BUBBLE MÚLTIPLE ----------------------------------------
        bubble_radius = self.bubble_base + self.bubble_vel_k * vx
        close_mask    = (ranges > self.min_range) & (ranges < bubble_radius)

        for idx in np.where(close_mask)[0]:
            dist   = ranges[idx]
            b_ang  = math.atan2(bubble_radius, max(dist, 1e-3))
            b_half = int(b_ang / msg.angle_increment)
            b_s    = max(0,           idx - b_half)
            b_e    = min(len(ranges), idx + b_half + 1)
            ranges[b_s:b_e] = 0.0

        # -------- SAFE MASK -----------------------------------------------
        forward_w = np.cos(angles)
        ttc_dyn   = self.ttc_threshold * (0.5 + 0.5 * forward_w)
        safe_mask = (
            (ttc    > ttc_dyn)           &  # seguridad temporal
            (ranges > self.min_clearance)   # seguridad espacial
        )

        # 🔹 Calcular ancho mínimo en índices (para filtrar gaps pequeños)
        min_gap_width_idx = max(1, int(
            math.radians(self.min_gap_width_deg) / msg.angle_increment
        ))

        # -------- GAPS --------
        gaps = self._find_gaps(safe_mask, min_gap_width_idx)
        corner_angle = self._corner_escape_angle(corner_ranges, angles)

        if corner_angle is not None:
            best_angle = corner_angle
            self.no_gap_counter = 0
        elif not gaps:
            self.no_gap_counter += 1
            best_fallback = self._find_best_fallback_angle(
                ranges, angles
            )
            if best_fallback is not None:
                best_angle = best_fallback
            elif self.no_gap_counter > 5:
                best_angle = self.fallback_angle * self.search_dir
                self.search_dir *= -1.0
                self.no_gap_counter = 0
                self.get_logger().warn(
                    f"Sin gaps validos -> busqueda ({best_angle:+.2f} rad)"
                )
            else:
                best_angle = self.prev_angle

        else:
            best_angle = self._score_gaps(gaps, ranges, angles, msg.range_max, msg.angle_increment)
            self.no_gap_counter = 0  # resetear contador si encontramos gap válido

        # -------- LIMITADOR DE RATE --------
        # En curvas el LiDAR puede cambiar de "mejor gap" de un borde al otro.
        # Limitar el salto evita oscilaciones sin retrasar mucho el giro.
        step = best_angle - self.prev_angle
        if abs(step) > self.max_angle_step:
            best_angle = self.prev_angle + math.copysign(self.max_angle_step, step)

        # -------- SUAVIZADO --------
        best_angle      = self.alpha * self.prev_angle + (1.0 - self.alpha) * best_angle
        best_angle      = float(np.clip(best_angle, -self.max_target_angle, self.max_target_angle))
        self.prev_angle = best_angle

        # -------- PUBLICAR --------
        a = Float32(); a.data = best_angle; self.pub_angle.publish(a)
        t = Float32(); t.data = min_ttc;    self.pub_ttc.publish(t)

    # -------------------------------------------------------
    def _find_gaps(self, mask, min_width_idx):
        """
        Encuentra gaps contiguos en el mask, filtrando los menores a min_width_idx.
        Retorna lista de tuplas (start_idx, end_idx).
        """
        gaps, start = [], None
        for i, v in enumerate(mask):
            if v and start is None:
                start = i
            elif not v and start is not None:
                width = i - start
                # 🔹 Solo agregar si cumple ancho mínimo
                if width >= min_width_idx:
                    gaps.append((start, i - 1))
                start = None
        # Caso final: gap que llega al último índice
        if start is not None:
            width = len(mask) - start
            if width >= min_width_idx:
                gaps.append((start, len(mask) - 1))
        return gaps

    # -------------------------------------------------------
    def _median_filter(self, ranges, window):
        if window <= 1 or ranges.size < window:
            return ranges

        pad = window // 2
        padded = np.pad(ranges, (pad, pad), mode='edge')
        filtered = np.empty_like(ranges)
        for i in range(ranges.size):
            filtered[i] = np.median(padded[i:i + window])
        return filtered

    # -------------------------------------------------------
    def _extend_disparities(self, ranges, angle_increment, range_max):
        protected = ranges.copy()
        half_width = 0.5 * self.vehicle_width + self.safety_margin
        valid = (ranges > self.min_range) & (ranges < range_max)
        jumps = np.where(valid[:-1] & valid[1:] & (np.abs(np.diff(ranges)) > self.disparity_threshold))[0]

        for i in jumps:
            left = ranges[i]
            right = ranges[i + 1]
            near_idx = i if left < right else i + 1
            far_idx = i + 1 if left < right else i
            near_dist = max(ranges[near_idx], self.min_range)
            cover_angle = math.atan2(half_width, near_dist)
            cover = max(1, int(math.ceil(cover_angle / max(angle_increment, 1e-6))))

            if far_idx > near_idx:
                start = near_idx
                end = min(ranges.size, near_idx + cover + 1)
            else:
                start = max(0, near_idx - cover)
                end = near_idx + 1

            protected[start:end] = np.minimum(protected[start:end], near_dist)

        return protected
    
    # -------------------------------------------------------
    def _score_gaps(self, gaps, ranges, angles, range_max, angle_increment):
        """Calcula puntuación para cada gap y retorna el ángulo del mejor."""
        scores = []
        margin_idx = max(1, int(math.radians(self.target_margin_deg) / angle_increment))

        for gs, ge in gaps:
            width_idx = ge - gs + 1
            ts = min(ge, gs + margin_idx)
            te = max(ts, ge - margin_idx)
            gap_ranges = ranges[ts:te+1]
            
            # 1. Profundidad mínima (detecta si el hueco se cierra rápido)
            min_depth = float(np.min(gap_ranges))
            
            # 2. Profundidad media (cuánto espacio real hay dentro)
            avg_depth = float(np.mean(gap_ranges))
            
            # 3. Punto objetivo dentro del gap: evita bordes y cambios bruscos de lado.
            idxs = np.arange(ts, te + 1)
            edge_clearance = np.minimum(idxs - gs, ge - idxs) / max(1, width_idx)
            depth_norm = np.clip(gap_ranges / range_max, 0.0, 1.0)
            forward_score = np.maximum(np.cos(angles[idxs]), 0.0)
            lookahead_score = np.clip(
                gap_ranges * np.maximum(np.cos(angles[idxs]), 0.0) / range_max,
                0.0,
                1.0,
            )
            turn_cost = np.abs(angles[idxs])
            switch_cost = np.abs(angles[idxs] - self.prev_angle)
            side_switch_cost = np.where(np.sign(angles[idxs]) != np.sign(self.prev_angle), 1.0, 0.0)
            point_scores = (
                0.34 * depth_norm
                + 0.24 * edge_clearance
                + self.front_bias_weight * forward_score
                + 0.26 * lookahead_score
                - 0.04 * turn_cost
                - self.hysteresis_weight * switch_cost
                - 0.04 * side_switch_cost
            )
            best_idx = int(idxs[int(np.argmax(point_scores))])
            best_angle = float(angles[best_idx])
            
            # 4. Penalización si es un callejón (poco profundo o se cierra bruscamente)
            deadend_pen = 0.0
            if min_depth < self.min_depth_threshold:
                deadend_pen = self.deadend_weight * (1.0 - min_depth / self.min_depth_threshold)
            
            # 5. Puntuación normalizada
            w_norm = width_idx / len(angles)
            d_norm = avg_depth / range_max
            side_bias = self._curve_side_bias(ranges, angles, best_angle)
            forward_depth = max(0.0, avg_depth * math.cos(best_angle)) / range_max
            center_penalty = 0.05 * abs(best_angle)
            continuity_penalty = 0.08 * abs(best_angle - self.prev_angle)
            score = (
                (0.46 * w_norm)
                + (0.30 * d_norm)
                + (0.24 * forward_depth)
                + (self.curve_side_weight * side_bias)
                - deadend_pen
                - center_penalty
                - continuity_penalty
            )
            
            scores.append((score, best_angle))
        
        # Devuelve el ángulo del gap con mayor puntuación
        if scores:
            _, best = max(scores, key=lambda x: x[0])
            return best
        return 0.0  # fallback por seguridad

    # -------------------------------------------------------
    def _sector_min(self, ranges, angles, a0, a1):
        mask = (angles >= a0) & (angles <= a1) & (ranges > self.min_range)
        vals = ranges[mask]
        return float(np.min(vals)) if vals.size else float('inf')

    # -------------------------------------------------------
    def _sector_score(self, ranges, angles, a0, a1):
        mask = (angles >= a0) & (angles <= a1) & (ranges > self.min_range)
        vals = ranges[mask]
        if vals.size == 0:
            return 0.0
        return float(np.percentile(vals, 70))

    # -------------------------------------------------------
    def _curve_side_bias(self, ranges, angles, candidate_angle):
        left = self._sector_score(ranges, angles, math.radians(18.0), math.radians(80.0))
        right = self._sector_score(ranges, angles, math.radians(-80.0), math.radians(-18.0))

        if left <= 0.0 and right <= 0.0:
            return 0.0

        side_opening = (left - right) / max(left + right, 1e-3)
        return side_opening * math.sin(candidate_angle)

    # -------------------------------------------------------
    def _corner_escape_angle(self, ranges, angles):
        front_min = self._sector_min(ranges, angles, math.radians(-18.0), math.radians(18.0))
        left_min = self._sector_min(ranges, angles, math.radians(18.0), math.radians(85.0))
        right_min = self._sector_min(ranges, angles, math.radians(-85.0), math.radians(-18.0))

        front_closed = front_min < self.corner_front_dist
        side_pinched = left_min < self.corner_side_dist or right_min < self.corner_side_dist
        both_sides_tight = left_min < self.corner_side_dist and right_min < self.corner_side_dist

        # Una pared lateral cerca es normal en curva. El modo escape solo debe
        # entrar si tambien hay frente cerrado o si ambos lados estan apretados.
        corner_detected = front_closed or (side_pinched and both_sides_tight)

        if corner_detected and self.corner_hold <= 0:
            left_score = self._sector_score(ranges, angles, math.radians(20.0), math.radians(100.0))
            right_score = self._sector_score(ranges, angles, math.radians(-100.0), math.radians(-20.0))
            self.corner_dir = 1.0 if left_score >= right_score else -1.0
            self.corner_hold = self.corner_hold_scans
        elif not corner_detected and self.corner_hold <= 0:
            return None

        if self.corner_hold > 0:
            self.corner_hold -= 1
            return self.corner_dir * self.fallback_angle

        return None
    
    # -------------------------------------------------------
    def _find_best_fallback_angle(self, ranges, angles):
        """
        Fallback cuando no hay gaps validos:
        busca el ángulo con mayor distancia segura dentro del FOV.
        """
        # Filtrar solo rangos validos y dentro de clearance minimo.
        valid_mask = ranges > self.min_clearance
        
        if not np.any(valid_mask):
            return None
        
        # Puntuar cada ángulo válido: priorizar distancia + centralidad
        forward_w = np.cos(angles)
        scores = (
            0.6 * (ranges / np.max(ranges)) +      # distancia normalizada
            0.3 * forward_w +                      # preferir frente
            0.1 * np.exp(-np.abs(angles) / 0.5)    # suavizar preferencia central
        )
        scores[~valid_mask] = -np.inf  # descartar inválidos
        
        best_idx = np.argmax(scores)
        return float(angles[best_idx])


# -------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = FollowGapFinder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
