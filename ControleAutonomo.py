"""Ciclo da exploração. O despacho serial fica em uma única thread do painel."""
from dataclasses import dataclass
from collections import Counter
import math
import random
import time
from statistics import median

from Navegacao import CELL, MapaAutomatico, cell, delta, midpoint, relative, returns


@dataclass(frozen=True)
class Abertura:
    first: int
    last: int
    depth: float

    @property
    def center(self):
        return (self.first + self.last) / 2

    @property
    def width(self):
        # Corda entre os raios extremos na menor distância observada.
        return 2 * min(self.depth, 100) * math.sin(math.radians(self.last - self.first) / 2)


# Distância frontal (cm, medida no sensor) em que o avanço é cortado.
# O robô anda livre e só para quando o obstáculo está quase à frente.
STOP_CM = 15


def encontrar_aberturas(points, angular_step, min_depth=STOP_CM):
    """Agrupa ecos úteis sem atravessar setores ausentes ou sem retorno."""
    runs = []
    current = []
    for angle, cm in sorted(points):
        if current and (cm is None or not min_depth < cm <= 400 or angle - current[-1][0] != angular_step):
            runs.append(current)
            current = []
        if cm is not None and min_depth < cm <= 400:
            current.append((angle, cm))
    runs.append(current)
    return [Abertura(run[0][0], run[-1][0], min(cm for _, cm in run))
            for run in runs if len(run) >= 2]


class StopRequested(Exception):
    pass


class Navigator:
    def __init__(self, bridge, arena_map, interrupt, notify):
        self.bridge = bridge
        self.map = arena_map
        self.interrupt = interrupt
        self.notify = notify
        self.owns_session = False
        self.automatic = isinstance(arena_map, MapaAutomatico)
        self.valid_scan = False
        self.scan_points = []
        self.scan_kind = "full"
        self.quick_supported = False
        self.side_readings_current = False
        self.turn_attempts = set()
        self.survey_turns = Counter()
        self.survey_turn_pending = False
        self.since_scan = 0.0
        self.advanced_since_scan = False
        self.turn_budget_used = 0
        self.last_direction = None
        self.forward_limit = 350
        # Detecção de "distância igual": o robô avançou e o sonar mediu o
        # mesmo valor, ou seja, não saiu do lugar. Vide same_distance/kick.
        self.last_front = None
        self.same_front = 0
        self.forward_pulse = False
        self.reverse_limit = 0
        self.rear_origin = None
        self.rear_heading = None
        self.forward_at = 0.0
        self.wait_reason = "Aguardando passagem segura"
        self.deferred_frontiers = {}
        self.blocked_edges = {}
        self.frontier_baseline = set()
        self.frontier_observations = 0
        self.inspected_edges = set()
        self.deferred_edge_points = {}
        self.edge_visible = set()
        self.edge_observations = 0
        self.scan_sequence = 0
        self.edge_scan_seen = 0
        self.edge_wait = ""

    def check_stop(self):
        if self.interrupt.is_set():
            raise StopRequested

    def command(self, action):
        self.check_stop()
        status, response = self.bridge.request(action)
        if status != 200:
            raise RuntimeError(response)
        if self.owns_session and not response.get("autoActive"):
            self.owns_session = False
            raise RuntimeError("Sessão autônoma encerrada na ESP32.")
        return response

    def wait_for(self, check, limit):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            state = self.command("state")
            if state["state"] == "error":
                raise RuntimeError("A ESP32 reportou falha no servo.")
            if check(state):
                return state
            self.interrupt.wait(.08)
        raise RuntimeError("A ESP32 não concluiu a operação a tempo.")

    def observe(self):
        prefix = "Inspecionando bordas · " if getattr(self.map,"edge_target",None) is not None else ""
        self.notify(prefix + "Atualizando mapa · rodas paradas")
        self.command("start")
        reported = 0

        def scan_finished(state):
            nonlocal reported
            if state["state"] == "done":
                return True
            count = len(state.get("points", ()))
            if count > reported and (count - reported >= 4 or count == 19):
                reported = count
                status = "Sensor voltando ao centro" if count == 19 else f"Varredura · {count}/19 ângulos"
                self.notify(prefix + status + " · rodas paradas")
            return False

        state = self.wait_for(scan_finished, 45)
        self.scan_points = state["points"]
        self.scan_kind = "full"
        self.side_readings_current = True
        self.since_scan = 0.0
        self.turn_budget_used = 0
        self.valid_scan = any(returns(self.scan_points))
        self.map.scan(state["points"])
        self.scan_sequence += 1
        summary = "Posição de referência confirmada" if self.map.localized else "Posição estimada"
        if self.map.clearing:
            summary += f" · {len(self.map.clearing)} marca(s) com 1 de 2 confirmações de remoção"
        if getattr(self.map,"awaiting_echo",None):
            summary += f" · {len(self.map.awaiting_echo)} aguardando confirmação de eco"
        self.notify(prefix + summary)

    def quick_observe(self):
        self.notify("Leitura rápida · rodas paradas")
        self.command("probe")
        state = self.wait_for(lambda data: data["state"] == "done",12)
        points = state["points"]
        if (state.get("scanKind") != "quick" or state["angle"] != 90
                or [angle for angle,_ in points] != [30,60,90,120,150]):
            raise RuntimeError("Sondagem curta incompleta.")
        self.scan_points = points
        self.scan_kind = "quick"
        self.side_readings_current = True
        self.map.quick_observation(points)
        front = dict(points).get(90)
        if front is None:
            # A sondagem usa três amostras por ponto. Se elas discordam,
            # confirma só a frente com o servo já parado em 90°.
            self.notify("Confirmando eco frontal · rodas paradas")
            return self.front_probe(sample_count=5)
        return front

    def move(self, direction, amount, rate):
        # A ESP32 verifica a frente durante o avanço. O supervisório
        # só decide a próxima manobra depois que as rodas param.
        limit = {"b": self.reverse_limit, "f": self.forward_limit}.get(direction,350)
        duration = min(limit, int(amount / rate * 1000))
        if duration < 40:
            return False
        self.notify({"f": "Avançando", "l": "Girando à esquerda", "r": "Girando à direita",
                     "b": "Recuando pelo trecho conhecido"}[direction])
        before = self.map.pose
        self.command(f"auto_{direction}_{duration}")
        state = self.wait_for(lambda s: not s["motorBusy"], 4)
        elapsed = state["autoElapsedMs"]
        self.last_direction = direction if elapsed else None
        self.forward_pulse = direction == "f" and bool(elapsed)
        if elapsed:
            self.map.integrate(direction, elapsed)
            self.side_readings_current = False
            if direction in {"f","b"} and cell(before.x,before.y) != cell(self.map.pose.x,self.map.pose.y):
                self.turn_attempts.clear()
            if direction in {"f","b"}:
                self.since_scan += elapsed * rate / 1000
        outcome = state["autoEnd"]
        if self.automatic and elapsed:
            if direction == "f":
                self.advanced_since_scan = True
                if (self.rear_origin is None or abs(delta(before.heading,self.rear_heading)) > 5
                        or time.monotonic()-self.forward_at > 90):
                    self.rear_origin, self.rear_heading = before, before.heading
                self.forward_at = time.monotonic()
            elif direction in {"l","r"}:
                # Uma rotação de 25° consome uma unidade. Giros curtos
                # consomem pelo menos meia unidade para limitar as tentativas.
                degrees = abs(delta(self.map.pose.heading, before.heading))
                self.turn_budget_used += max(.5, degrees/25)
                # Um giro no lugar conserva o trecho percorrido. A ré só
                # volta a ser elegível se o rumo se realinhar com esse trecho.
        if self.automatic and direction == "f" and outcome in {"e","o"}:
            self.map.blocked.add(self.map.chave_direcao(self.map.pose.heading))
            self.wait_reason = ("Sem eco frontal" if outcome == "e" else "Obstáculo frontal")
            self.notify(self.wait_reason + " · procurando outro caminho")
            return False
        if outcome == "e":
            raise RuntimeError("Sem eco frontal válido. Avanço interrompido.")
        if outcome == "s":
            raise StopRequested
        if outcome not in {"o", "t"}:
            raise RuntimeError("Resposta de movimento inválida.")
        if outcome == "o":
            self.notify("Obstáculo frontal. Rodas paradas")
        return bool(elapsed) or outcome == "o"

    def front_probe(self, sample_count=3):
        # O comando echo é diagnóstico e não cria sessão. Primeiro confirma
        # a concessão USB e a posição física comandada, com rodas já paradas.
        state = self.command("state")
        if state["angle"] != 90 or state["motorBusy"]:
            return None
        samples = []
        for _ in range(sample_count):
            self.check_stop()
            code, data = self.bridge.request("echo")
            if code != 200:
                raise RuntimeError(data)
            cm = data["pulseUs"] * .0343 / 2
            if data["angle"] == 90 and 2 <= cm <= 400:
                samples.append(cm)
            if self.interrupt.wait(.07):
                raise StopRequested
        # Uma leitura próxima tem precedência sobre as demais.
        if any(cm <= STOP_CM for cm in samples):
            return min(samples)
        if len(samples) < 3:
            return None
        # O filtro exige três ecos que concordem, aplicando a mesma
        # tolerância de 5 cm ou 10% usada na varredura pela ESP32.
        center = median(samples)
        tolerance = max(5, center * .10)
        agreeing = [cm for cm in samples if abs(cm - center) <= tolerance]
        # Esta leitura autoriza avaliar a manobra local. Ela não altera
        # ocupação nem conta como confirmação de remoção do mapa.
        return median(agreeing) if len(agreeing) >= 3 else None

    def turn_key(self, degrees):
        pose = self.map.pose
        return (*cell(pose.x,pose.y),round(pose.heading/15)%24,degrees)

    def gap_turns(self):
        m = self.map
        points = self.scan_points if self.side_readings_current else []
        spacing = 30 if self.scan_kind == "quick" else 10
        openings = encontrar_aberturas(points, spacing)
        cards = {}
        for side, sign in (("l", -1), ("r", 1)):
            echoes = [cm for angle, cm in points if (angle - 90) * sign > 0 and cm is not None]
            reason = "Aguardando leitura no novo rumo" if not self.side_readings_current else "Sem eco lateral"
            if echoes:
                reason = "Abertura estreita ou sem feixes consecutivos"
            cards[side] = (min(echoes) if echoes else None, reason)

        if self.scan_kind == "full":
            # A faixa de 45 cm é exigida para tracionar à frente. Uma
            # lateral mais curta ainda pode permitir girar no próprio eixo.
            # Usamos feixes contíguos de um só lado e conferimos toda a
            # área varrida antes de acionar as rodas.
            for sign in (-1, 1):
                lateral = [(angle, cm) for angle, cm in points if (angle - 90) * sign > 0]
                shallow = encontrar_aberturas(lateral, spacing, min_depth=m.arena.radius)
                openings.extend(gap for gap in shallow if gap.depth <= STOP_CM)
        ranked = sorted(openings, key=lambda g: (-g.width, abs(g.center - 90), g.center))
        options = []
        for gap in ranked:
            offset = gap.center - 90
            if gap.width < m.arena.robot_width + 10 or not offset:
                continue
            side = "l" if offset < 0 else "r"
            if any(direction == side for _, direction, _ in options):
                continue
            if m.direction_blocked(m.pose.heading + offset):
                cards[side] = (gap.depth, "Rumo bloqueado na última tentativa")
                continue
            rate = m.arena.left_rate if offset < 0 else m.arena.right_rate
            primary = min(abs(offset), 25)
            sizes = [primary] + [size for size in (15, 10, 5) if size < primary]
            blockers = set()
            turn = 0
            for size in sizes:
                candidate = math.copysign(size, offset)
                if self.turn_key(candidate) in self.turn_attempts or size / rate < .040:
                    continue
                cells = m.swept_blockers(turn=candidate)
                if not cells:
                    turn = candidate
                    break
                if not blockers or len(cells) < len(blockers):
                    blockers = cells
            if turn:
                options.append((gap, side, turn))
                label = "Folga para girar" if gap.depth <= STOP_CM else "Abertura estimada"
                cards[side] = (gap.depth, f"{label}: {gap.width:.0f} cm")
                m.maneuver_blockers.pop(side, None)
            else:
                if blockers:
                    m.maneuver_blockers[side] = blockers
                cards[side] = (gap.depth, "Chassi sem folga no giro" if blockers else "Giros já avaliados")
        return options, cards

    def scan_budget(self):
        # Em trecho saudável a frente é conferida a cada pulso. O orçamento
        # maior reduz pausas sem dispensar a verificação de folga no mapa.
        if (self.quick_supported and self.valid_scan and self.map.uncertainty <= 8
                and not self.map.clearing):
            # Com folga e pose estável, permite mais pulsos. Cada
            # pulso ainda exige frente livre e respeita o limite em cm.
            return 150, 4
        return 25, 2

    def survey_turn(self):
        """Gira só para observar, sem presumir que há passagem para avançar."""
        if not self.valid_scan:
            return False
        m = self.map
        pose = m.pose
        position = cell(pose.x,pose.y)
        choices = sorted((-1,1),key=lambda sign: (self.survey_turns[position,sign],sign))
        # Se a célula ocupada bloquear 10°, ainda pode haver folga
        # para observar após 5°. Ambas as manobras usam a mesma margem.
        for size in (10,5):
            for sign in choices:
                turn = sign * size
                key = self.turn_key(turn)
                rate = m.arena.left_rate if sign < 0 else m.arena.right_rate
                if self.survey_turns[position,sign] >= 2 or key in self.turn_attempts or size / rate < .040:
                    continue
                blockers = m.swept_blockers(turn=turn)
                side = "l" if sign < 0 else "r"
                if blockers:
                    m.maneuver_blockers[side] = blockers
                    distance, _ = m.directions.get(side, (None, ""))
                    m.directions[side] = (distance, "Chassi sem folga no giro")
                    continue
                self.turn_attempts.add(key)
                self.survey_turns[position,sign] += 1
                m.maneuver_blockers.pop(side, None)
                m.selected_direction = side
                direction = "esquerda" if sign < 0 else "direita"
                self.notify(f"Giro de observação de {size}° à {direction}")
                if self.turn(turn):
                    self.survey_turn_pending = self.quick_supported
                    return True
        m.selected_direction = None
        return False

    def safe_forward_step(self, front, route_distance=math.inf, minimum_ms=100):
        m = self.map
        if front is None or front <= STOP_CM or m.uncertainty > 30:
            return None
        speed = m.arena.speed
        limit = min(speed*self.forward_limit/1000, self.scan_budget()[0]-self.since_scan,
                    front-STOP_CM, route_distance)
        for distance in dict.fromkeys((limit, *(speed*ms/1000 for ms in (1500,1200,900,700,550,450,350,250,180,150,100)))):
            if not speed*minimum_ms/1000 <= distance <= limit:
                continue
            if m.swept_clear(distance=distance):
                m.maneuver_blockers.pop("f",None)
                return distance
            m.maneuver_blockers["f"] = m.swept_blockers(distance=distance)
        return None

    def straight_route_distance(self, path):
        pose = self.map.pose
        fx,fy = relative(90,1,pose.heading)
        distance = 0.0
        for x,y in path:
            dx,dy = x-pose.x,y-pose.y
            ahead = dx*fx+dy*fy
            if ahead <= distance or abs(dx*fy-dy*fx) > CELL/2:
                break
            distance = ahead
        return distance

    def decision(self, front, allow_turn, allow_forward=True):
        m = self.map
        m.selected_direction = None
        m.selected_gap = None
        m.maneuver_blockers = {}
        step = self.safe_forward_step(front) if allow_forward else None
        forward = step is not None
        options, cards = self.gap_turns()
        freason = ("Sem eco confiável" if front is None else f"Obstáculo até {STOP_CM:.0f} cm"
                   if front <= STOP_CM else "Passagem livre" if forward else "Faixa sem folga confirmada")
        m.directions = {**cards, "f": (front, freason), "b": (None, "Avaliada se os lados bloquearem")}
        if forward:
            m.selected_direction = "f"
            return self.move("f",step,m.arena.speed)
        if not allow_turn:
            return False
        if m.uncertainty <= 30:
            for gap, direction, turn in options:
                m.selected_direction = direction
                m.selected_gap = (m.pose, gap)
                m.directions[direction] = (gap.depth, f"Giro {turn:+.0f}° · folga {gap.width:.0f} cm")
                self.turn_attempts.add(self.turn_key(turn))
                if self.turn(turn):
                    return True
            m.selected_direction = None
            m.selected_gap = None
            # Antes de explorar um rumo sem abertura conhecida, recua pelo
            # trecho verificado. A sondagem curta não autoriza essa manobra.
            if self.scan_kind == "full":
                if self.backtrack():
                    return True
            else:
                m.directions["b"] = (None, "Aguardando varredura completa")
            if self.survey_turn():
                return True
        self.wait_reason = "Posição incerta" if m.uncertainty > 30 else freason + " · sem manobra com folga"
        return False

    def next_move(self):
        m, a = self.map, self.map.arena
        pose = m.pose
        if self.automatic and not self.valid_scan:
            self.wait_reason = "Sem eco válido · mapa anterior preservado"
            return False
        if self.automatic and m.uncertainty > 30:
            self.wait_reason = "Posição incerta · aguardando nova referência"
            return False
        path = m.route()
        can_turn = m.clear_disk(pose.x, pose.y)
        if path:
            target = path[0]
            distance = math.hypot(target[0]-pose.x,target[1]-pose.y)
            heading = math.degrees(math.atan2(target[0]-pose.x,target[1]-pose.y))
            turn = delta(heading,pose.heading)
            if abs(turn) > 12:
                if can_turn and self.turn(turn):
                    return True
            else:
                step = min(distance,a.speed*.350)
                # Valida a faixa no rumo estimado, pois a rota passa pelo
                # centro da célula e a pose nem sempre está nesse centro.
                for cm in range(1,math.ceil(step)+1):
                    dx,dy = relative(90,min(cm,step),pose.heading)
                    if not m.clear_disk(pose.x+dx,pose.y+dy):
                        break
                else:
                    return self.move("f",step,a.speed)
        elif can_turn:
            current = cell(pose.x,pose.y)
            heading = round(pose.heading/30)%12
            for step in (1,-1,2,-2,3,-3,4,-4,5,-5,6):
                if (*current,(heading+step)%12) not in m.visited:
                    return self.turn(delta(((heading+step)%12)*30,pose.heading))
        if self.automatic and self.backtrack():
            return True
        if self.automatic:
            self.wait_reason = ("Folga insuficiente para girar · sem caminho seguro para recuar"
                                if not can_turn else "Sem rota verificada · sem caminho seguro para recuar")
            if not m.localized and self.rear_origin is not None:
                self.wait_reason = "Posição incerta · ré bloqueada até confirmar a pose"
        return False

    def backtrack(self):
        m = self.map
        pose = m.pose
        if not self.reverse_limit:
            m.directions["b"] = (None, "Ré indisponível na ESP32")
            return False
        if self.rear_origin is None or time.monotonic()-self.forward_at > 90:
            m.directions["b"] = (None, "Sem trecho recente atrás")
            return False
        if not m.localized:
            m.directions["b"] = (None, "Aguardando posição confirmada")
            return False
        if abs(delta(pose.heading,self.rear_heading)) > 5:
            m.directions["b"] = (None, "Chassi fora do rumo do trecho")
            return False
        fx,fy = relative(90,1,self.rear_heading)
        dx,dy = pose.x-self.rear_origin.x,pose.y-self.rear_origin.y
        if abs(dx*fy-dy*fx) > 2:
            m.directions["b"] = (None, "Chassi fora do trecho percorrido")
            return False
        # Reserva 0,5 cm na origem e não extrapola o trecho já percorrido.
        # A folga é conferida ao longo do pulso, com o retângulo do chassi.
        remaining = dx*fx+dy*fy-.5
        rate = m.arena.reverse_speed or m.arena.speed
        step = min(remaining,rate*self.reverse_limit/1000)
        if step < rate*.040:
            m.directions["b"] = (None, "Limite do trecho percorrido")
            return False
        for cm in range(math.ceil(step)+1):
            bx,by = relative(90,-min(cm,step),pose.heading)
            if not m.clear_reverse_body(pose.x+bx,pose.y+by):
                m.directions["b"] = (None, "Sem folga atrás no mapa")
                return False
        m.directions["b"] = (step, "Pulso pelo trecho percorrido")
        m.selected_direction = "b"
        return self.move("b",step,rate)

    def same_distance(self, front):
        """Indica que o robô avançou e a distância frontal não mudou.

        Compara leituras consecutivas feitas depois de pulsos de avanço
        (tolerância de 1 cm). Duas repetições seguidas significam que as
        rodas giraram sem tirar o chassi do lugar.
        """
        repeated = (front is not None and self.last_front is not None
                    and self.forward_pulse and abs(front - self.last_front) <= 1.0)
        self.same_front = self.same_front + 1 if repeated else 0
        self.last_front = front
        return self.same_front >= 2

    def kick(self):
        """Chuta um giro de 25° para um lado escolhido ao acaso.

        Ignora a checagem de folga do mapa, que pode estar presa numa
        marca errada. A ESP32 continua cortando qualquer avanço a STOP_CM.
        """
        self.same_front = 0
        self.last_front = None
        direction = random.choice(("l", "r"))
        rate = self.map.arena.left_rate if direction == "l" else self.map.arena.right_rate
        self.map.selected_direction = direction
        self.notify("Distância igual · chutando giro à " + ("esquerda" if direction == "l" else "direita"))
        return self.move(direction, 25, rate)

    def turn(self, degrees):
        m = self.map
        if self.automatic:
            if not m.swept_clear(turn=max(-30,min(degrees,30))):
                return False
        elif not m.clear_disk(m.pose.x,m.pose.y):
            return False
        direction = "l" if degrees < 0 else "r"
        rate = m.arena.left_rate if direction == "l" else m.arena.right_rate
        return self.move(direction, min(abs(degrees), 30), rate)

    def plan_frontier(self):
        m = self.map
        current = cell(m.pose.x,m.pose.y)
        target = m.frontier_target
        if target == current:
            revealed = any(key in m.cells for key in self.frontier_baseline)
            self.frontier_observations += 1
            if revealed or self.frontier_observations >= 2:
                self.deferred_frontiers[target] = m.frontier_signature(target)
                target = None
            else:
                m.edge_target = None
                self.edge_wait = ""
                m.frontier_path = []
                m.maneuver_blockers = {}
                self.notify("Observando a fronteira novamente")
                return

        excluded = {edge for edge, signature in self.blocked_edges.items()
                    if signature == (m.frontier_signature(edge[0]),m.frontier_signature(edge[1]))}
        chosen,path = m.plan_frontier(target,self.deferred_frontiers,excluded)
        if chosen != target and target is not None:
            self.deferred_frontiers[target] = m.frontier_signature(target)
        if chosen != m.frontier_target:
            self.frontier_baseline = m.frontier_evidence(chosen) if chosen is not None else set()
            self.frontier_observations = 0
        m.frontier_target, m.frontier_path = chosen,path
        if chosen is not None:
            m.edge_target = None
            self.edge_wait = ""
        else:
            self.plan_edges(current, excluded)

    def plan_edges(self, current, excluded):
        m = self.map
        target = m.edge_target
        edges = m.edge_cells()
        self.inspected_edges.intersection_update(edges)
        # Conta uma observação por varredura completa, nunca por chamada
        # ao planejador ou por sondagem curta no caminho.
        if (target == current and self.scan_sequence != self.edge_scan_seen
                and self.scan_kind == "full" and self.side_readings_current):
            self.edge_scan_seen = self.scan_sequence
            hits = self.edge_visible & m.last_scan_hits & edges
            self.inspected_edges.update(hits)
            if hits:
                self.edge_observations = 0
            elif self.edge_alignment() is None:
                self.edge_observations += 1
            if self.edge_observations >= 2:
                self.deferred_edge_points[target] = m.frontier_signature(target)
                target = None
        remaining = edges - self.inspected_edges
        chosen, path, visible = (m.plan_edge(target,remaining,self.deferred_edge_points,excluded)
                                 if remaining else (None,[],set()))
        changed = chosen != m.edge_target
        if changed:
            self.edge_observations = 0
        m.edge_target, m.frontier_path = chosen,path
        self.edge_visible = visible
        self.edge_wait = ""
        if chosen is not None:
            if changed:
                self.notify("Inspecionando bordas · rota de observação")
        elif edges:
            self.edge_wait = ("Bordas restantes sem rota segura" if remaining
                              else "Bordas alcançáveis verificadas")

    def edge_alignment(self):
        m = self.map
        if not self.valid_scan or m.uncertainty > 30:
            return None
        sx,sy = m.sonar_origin(m.pose)
        turns = []
        for key in self.edge_visible - self.inspected_edges:
            x,y = midpoint(key)
            turn = delta(math.degrees(math.atan2(x-sx,y-sy)),m.pose.heading)
            if abs(turn) > 85:
                turns.append(turn)
        for turn in sorted(set(turns),key=lambda angle: (abs(angle),angle)):
            rate = m.arena.left_rate if turn < 0 else m.arena.right_rate
            for size in (25,15,10,5):
                rotation = math.copysign(size,turn)
                if (size / rate >= .040 and self.turn_key(rotation) not in self.turn_attempts
                        and m.swept_clear(turn=rotation)):
                    return rotation
        return None

    def inspect_edge(self, allow_turn):
        m = self.map
        self.wait_reason = "Inspecionando bordas · varredura no ponto de observação"
        m.selected_direction = None
        rotation = (self.edge_alignment()
                    if allow_turn and self.side_readings_current and self.scan_kind == "full" else None)
        if rotation is None:
            return False
        self.turn_attempts.add(self.turn_key(rotation))
        m.selected_direction = "l" if rotation < 0 else "r"
        self.notify("Inspecionando bordas · alinhando o sonar")
        return self.turn(rotation)

    def pursue_frontier(self, front, allow_turn, replan=True):
        """Executa um trecho da rota e pede desvio apenas se ela bloquear."""
        m = self.map
        if self.edge_wait:
            if self.edge_wait == "Bordas restantes sem rota segura" and allow_turn:
                # Uma faixa frontal verificada pode revelar outra rota
                # antes de o robô voltar pelo trecho já percorrido.
                if self.decision(front, allow_turn=True, allow_forward=self.valid_scan):
                    return True
            self.wait_reason = self.edge_wait
            return False
        inspecting = m.edge_target is not None
        if inspecting and not m.frontier_path:
            return self.inspect_edge(allow_turn)
        if not inspecting and (m.frontier_target is None or not m.frontier_path or front is None or front <= STOP_CM):
            return self.decision(front,allow_turn)
        pose = m.pose
        if m.uncertainty > 30:
            self.wait_reason = "Posição incerta · aguardando varredura"
            return False
        waypoint = m.frontier_path[0]
        dx,dy = waypoint[0]-pose.x,waypoint[1]-pose.y
        turn = delta(math.degrees(math.atan2(dx,dy)),pose.heading)
        m.selected_gap = None
        m.selected_direction = None
        m.maneuver_blockers = {}
        m.directions["f"] = (front,"Via planejada" if front is not None and front > STOP_CM else "Aguardando eco livre")
        if abs(turn) > 12 and allow_turn:
            rate = m.arena.left_rate if turn < 0 else m.arena.right_rate
            for size in dict.fromkeys((min(abs(turn),25),15,10,5)):
                if size > abs(turn) or size / rate < .040:
                    continue
                rotation = math.copysign(size,turn)
                key = self.turn_key(rotation)
                if key not in self.turn_attempts and m.swept_clear(turn=rotation):
                    self.turn_attempts.add(key)
                    m.selected_direction = "l" if turn < 0 else "r"
                    self.notify("Alinhando para seguir a rota")
                    if self.turn(rotation):
                        return True
        elif abs(turn) <= 12 and front is not None and front > STOP_CM:
            straight = self.straight_route_distance(m.frontier_path)
            step = self.safe_forward_step(front,straight,minimum_ms=40)
            if step is not None:
                m.selected_direction = "f"
                known = any(visit[:2] == cell(*waypoint) for visit in m.visited)
                if inspecting:
                    self.notify("Inspecionando bordas · seguindo até o ponto de observação")
                else:
                    self.notify("Voltando por caminho conhecido" if known else "Indo para uma nova área")
                # Se a ESP32 vetar o pulso, a frente precisa ser medida
                # novamente antes de tentar outro avanço.
                return self.move("f",step,m.arena.speed)

        if not allow_turn:
            return False
        if not replan:
            if inspecting:
                self.wait_reason = "Bordas restantes sem rota segura"
                return False
            return self.decision(front,allow_turn=True)
        # Uma aresta rejeitada volta a ser elegível se a região mudar.
        origin,destination = cell(pose.x,pose.y),cell(*waypoint)
        self.blocked_edges[origin,destination] = (m.frontier_signature(origin),m.frontier_signature(destination))
        self.plan_frontier()
        if m.frontier_path and m.frontier_path[0] != waypoint:
            self.notify("Rota recalculada · seguindo pela área conhecida")
            return self.pursue_frontier(front,allow_turn=True,replan=False)
        if inspecting or self.edge_wait:
            self.wait_reason = self.edge_wait or "Bordas restantes sem rota segura"
            return False
        return self.decision(front,allow_turn=True)

    def step_after_scan(self, front):
        """Tenta um avanço útil quando o último ciclo ficou sem sair do lugar."""
        m = self.map
        if not self.valid_scan or m.uncertainty > 30 or m.edge_target == cell(m.pose.x,m.pose.y):
            return None
        step = self.safe_forward_step(front)
        if step is not None:
            m.selected_direction = "f"
            m.selected_gap = None
            m.directions["f"] = (front, "Passo após varredura")
            self.notify("Passo após varredura · frente livre")
            return self.move("f",step,m.arena.speed)
        return None

    def explore(self):
        while True:
            self.observe()
            self.plan_frontier()
            front = dict(self.scan_points).get(90)
            advanced = self.advanced_since_scan
            self.advanced_since_scan = False
            step = None
            if not advanced:
                if front is None and self.valid_scan:
                    self.notify("Confirmando eco frontal · rodas paradas")
                    front = self.front_probe(sample_count=5)
                step = self.step_after_scan(front)
            # Um pulso vetado na placa invalida a leitura que o autorizou.
            # Mantém a busca de desvio, sem reaproveitar o eco antigo.
            if step is False:
                front = None
            moved = step is True or self.pursue_frontier(front,allow_turn=True)
            if not moved and self.quick_supported and any(self.map.maneuver_blockers.values()):
                self.notify("Reavaliando a margem da manobra")
                moved = self.pursue_frontier(self.quick_observe(),allow_turn=True)
            if moved:
                # A cada pulso, a nova frente pode evitar até mesmo a
                # leitura curta. Se fechar, mede os lados antes de remapear.
                while True:
                    if self.survey_turn_pending:
                        self.survey_turn_pending = False
                        front = self.quick_observe()
                        if self.pursue_frontier(front,allow_turn=True):
                            continue
                        break
                    distance_budget, turn_budget = self.scan_budget()
                    if (self.since_scan >= distance_budget-self.map.arena.speed*.040
                            or self.turn_budget_used >= turn_budget):
                        reason = "distância percorrida" if self.turn_budget_used < turn_budget else "giros acumulados"
                        self.notify(f"Atualizando mapa · limite de {reason}")
                        break
                    target = self.map.frontier_target if self.map.frontier_target is not None else self.map.edge_target
                    if target is not None:
                        if cell(self.map.pose.x,self.map.pose.y) == target:
                            self.map.frontier_path = []
                            break
                        self.plan_frontier()
                    front_now = self.front_probe()
                    if self.same_distance(front_now) and self.kick():
                        break
                    if self.pursue_frontier(front_now, allow_turn=False):
                        continue
                    if self.quick_supported and self.pursue_frontier(self.quick_observe(), allow_turn=True):
                        continue
                    break
                continue
            if self.wait_reason.startswith(("Bordas","Inspecionando bordas")):
                self.notify(self.wait_reason)
            else:
                self.notify("Aguardando passagem segura" if self.wait_reason == "Aguardando passagem segura"
                            else "Aguardando passagem segura · "+self.wait_reason)
            for _ in range(4):
                if self.interrupt.wait(.5):
                    raise StopRequested
                self.command("state")

    def run(self):
        try:
            state = self.command("state")
            if state.get("autoVersion") != 1:
                return "Grave o firmware que oferece o protocolo autônomo."
            if not state["servoReady"] or not state["motorReady"] or state["motorBusy"]:
                return "Confira o servo e a ponte H e aguarde o robô parar."
            self.forward_limit = min(1500,max(350,state.get("forwardMaxMs",350)))
            self.reverse_limit = min(120,state.get("reverseMaxMs",0))
            self.quick_supported = bool(state.get("quickProbe"))
            self.command("auto_begin")
            self.owns_session = True
            if self.automatic:
                self.explore()
            for _ in range(180):
                self.observe()
                if not self.map.localized:
                    return "Navegação parada. Duas paredes não confirmaram a posição."
                if self.map.past_exit():
                    self.map.exited = True
                    return "Saída confirmada. Robô parado fora da arena."
                if not self.next_move():
                    return "Sem trajeto verificável. Saída não confirmada."
            return "Limite de exploração atingido. Robô parado."
        except StopRequested:
            return "Parado a pedido do operador."
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            return f"Navegação interrompida: {error}"
        finally:
            # A placa corta o PWM sozinha se o cabo cair durante um pulso.
            try:
                self.bridge.request("stop")
            except (OSError, ValueError):
                pass
