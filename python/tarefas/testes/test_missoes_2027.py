"""Regressão dos cenários, painéis, sensores e desvio da M2, e pontuação 2027."""
from itertools import pairwise
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

MISSOES = Path(__file__).resolve().parents[1] / "2027"
sys.path.insert(0, str(MISSOES))

from gerar_cenario import montar_m1, montar_m2, montar_mundo
from m2_barreiras import (
    ALTURA_MAXIMA_SIMBOLOS, ALTURA_MINIMA_SIMBOLOS, ALTURA_PAINEL, FOLGA_LATERAL,
    LARGURA_PAINEL, SEMENTE_DEMONSTRACAO, fronteiras_internas, painel_gabarito, paineis,
)
from m2_desvio import DesvioReativo, dentro_da_transicao, leitura_ultrassom
from m2_rotas import (GABARITO_TREINO, LADO_ARENA, PONTOS_ZONAS, ROTAS, ZONAS,
                      ler_gabarito, pontuar, pontos_rota, zona_em)
from testar_m2_gazebo import selecionar_rota
from voar_m2_r2 import alvo_ned, main as voar

RAIO_DRONE = .28


def _segmento_do_painel(painel):
    (x1, y1), (x2, y2) = painel.inicio, painel.fim
    dx, dy = x2 - x1, y2 - y1
    comprimento = math.hypot(dx, dy)
    ux, uy = dx / comprimento, dy / comprimento
    meio = painel.centro
    return ((meio[0] - ux * LARGURA_PAINEL / 2, meio[1] - uy * LARGURA_PAINEL / 2),
            (meio[0] + ux * LARGURA_PAINEL / 2, meio[1] + uy * LARGURA_PAINEL / 2))


def _raio(ponto, angulo, segmentos, alcance=4.0):
    """Simula o cone de um ultrassom: menor distância em três raios."""
    px, py = ponto
    menor = None
    for desvio in (-.13, 0, .13):
        dx, dy = math.cos(angulo + desvio), math.sin(angulo + desvio)
        for a, b in segmentos:
            ex, ey = b[0] - a[0], b[1] - a[1]
            denominador = dx * ey - dy * ex
            if abs(denominador) < 1e-12:
                continue
            t = ((a[0] - px) * ey - (a[1] - py) * ex) / denominador
            s = ((a[0] - px) * dy - (a[1] - py) * dx) / denominador
            if t >= 0 and 0 <= s <= 1 and t <= alcance:
                menor = t if menor is None else min(menor, t)
    return None if menor is None else round(menor, 2)


def _distancia_ao_segmento(posicao, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = max(0, min(1, ((posicao[0] - ax) * dx + (posicao[1] - ay) * dy)
                     / (dx * dx + dy * dy)))
    return math.hypot(posicao[0] - ax - t * dx, posicao[1] - ay - t * dy)


def simular_voo(semente, rota, quantidade=5, velocidade=1.6, passo_s=.05):
    """Percorre a rota com a mesma lógica de desvio, só com geometria offline."""
    paineis_sorteio = paineis(semente, quantidade)
    segmentos = [_segmento_do_painel(p) for p in paineis_sorteio]
    trajeto = [(zona, PONTOS_ZONAS[zona]) for zona in ROTAS[rota][0]]
    posicao = list(trajeto[0][1])
    menor_folga = float("inf")
    zonas = [trajeto[0][0]]
    for (zona_a, origem), (zona_b, alvo) in zip(trajeto, trajeto[1:]):
        yaw = math.atan2(alvo[1] - origem[1], alvo[0] - origem[0])

        def permitida(x, y, zona_a=zona_a, zona_b=zona_b):
            return dentro_da_transicao(x, y, (zona_a, zona_b))

        controle = DesvioReativo(permitida)
        setpoint = alvo
        for _ in range(20000):
            frente = _raio((posicao[0] + .2 * math.cos(yaw),
                            posicao[1] + .2 * math.sin(yaw)), yaw, segmentos)
            esquerda = _raio((posicao[0] + .2 * math.cos(yaw + math.pi / 2),
                              posicao[1] + .2 * math.sin(yaw + math.pi / 2)),
                             yaw + math.pi / 2, segmentos)
            direita = _raio((posicao[0] + .2 * math.cos(yaw - math.pi / 2),
                             posicao[1] + .2 * math.sin(yaw - math.pi / 2)),
                            yaw - math.pi / 2, segmentos)
            novo = controle.avaliar(tuple(posicao), alvo,
                                    {"frente": frente, "esquerda": esquerda,
                                     "direita": direita})
            setpoint = alvo if novo is None else novo
            if math.dist(posicao, alvo) <= .35:
                break
            dx, dy = setpoint[0] - posicao[0], setpoint[1] - posicao[1]
            distancia = math.hypot(dx, dy)
            if distancia > 1e-6:
                avanco = min(velocidade * passo_s, distancia)
                posicao[0] += dx / distancia * avanco
                posicao[1] += dy / distancia * avanco
            zona = zona_em(*posicao)
            if zona and zona != zonas[-1]:
                zonas.append(zona)
            for a, b in segmentos:
                menor_folga = min(menor_folga, _distancia_ao_segmento(posicao, a, b) - RAIO_DRONE)
        if zona_em(*posicao) != zona_b:
            raise AssertionError(f"Chegou em {zona_em(*posicao)}, esperava {zona_b}")
    return {"folga": menor_folga, "zonas": "".join(zonas), "posicao": posicao}


class Missoes2027Tests(unittest.TestCase):
    def preparar_m2(self, barreiras, semente=SEMENTE_DEMONSTRACAO):
        pasta = self.enterContext(TemporaryDirectory())
        _, mundo, drone = montar_mundo()
        montar_m2(mundo, drone, GABARITO_TREINO, barreiras, Path(pasta), semente)
        return mundo, drone

    def test_m1_usa_junta_soltar_e_alvo_selecionavel(self):
        _, mundo, drone = montar_mundo()
        montar_m1(mundo, drone, "esquerda")
        self.assertIsNotNone(mundo.find("model[@name='gancho']/link/collision"))
        self.assertIsNotNone(mundo.find("model[@name='alvo_esquerda']//sphere"))
        self.assertIsNone(mundo.find("model[@name='alvo_direita']//sphere"))
        junta = drone.find("plugin[@name='gz::sim::systems::DetachableJoint']")
        self.assertEqual(junta.findtext("child_model"), "gancho")
        self.assertEqual(junta.findtext("detach_topic"), "/s500/gancho/soltar")
        # A M1 não monta os ultrassons da M2.
        self.assertIsNone(drone.find("link[@name='base_link']/sensor[@name='ultrassom_frente']"))

    def test_m2_paineis_de_tres_por_dois_metros_e_gabarito_no_primeiro(self):
        mundo, drone = self.preparar_m2(5)
        self.assertEqual(drone.findtext("pose").split()[:2], ["1", "9"])
        zonas = [item for item in mundo.findall("model") if item.attrib["name"].startswith("zona_")]
        barreiras = [item for item in mundo.findall("model") if item.attrib["name"].startswith("barreira_")]
        self.assertEqual(len(zonas), 7)
        self.assertEqual(len(barreiras), 5)
        for zona in zonas:
            letra = zona.attrib["name"][-1]
            self.assertIsNotNone(zona.find(f".//visual[@name='rotulo_{letra}_0_0_visual']"))
            self.assertIsNone(zona.find(".//collision"))
        for barreira in barreiras:
            tamanho = [float(v) for v in barreira.findtext("link/visual/geometry/box/size").split()]
            self.assertEqual(tamanho[1:], [LARGURA_PAINEL, ALTURA_PAINEL])
            pose = [float(v) for v in barreira.findtext("pose").split()]
            self.assertAlmostEqual(pose[2], ALTURA_PAINEL / 2)
            self.assertIsNotNone(barreira.find("link/collision"))
        for letra in GABARITO_TREINO:
            disco = barreiras[0].find(f".//visual[@name='disco_{letra}_visual']")
            self.assertIsNotNone(disco)
            local = [float(v) for v in disco.findtext("pose").split()]
            altura_mundo = barreiras[0].findtext("pose").split()
            z = float(altura_mundo[2]) + local[2]
            self.assertGreaterEqual(z, ALTURA_MINIMA_SIMBOLOS)
            self.assertLessEqual(z, ALTURA_MAXIMA_SIMBOLOS)
            self.assertAlmostEqual(float(disco.findtext("geometry/cylinder/radius")), .10)
        eixos = mundo.find("model[@name='eixos_decolagem']")
        self.assertIsNotNone(eixos.find(".//visual[@name='eixo_X_visual']"))
        self.assertIsNotNone(eixos.find(".//visual[@name='eixo_Y_visual']"))

    def test_gabarito_na_fronteira_sc_mais_proxima_com_face_para_s(self):
        painel = painel_gabarito()
        self.assertEqual(set(painel.zonas), {"S", "C"})
        self.assertEqual(painel.centro, (5.0, 9.0))
        self.assertEqual(painel.face, -1)
        mundo, _ = self.preparar_m2(5)
        barreira = mundo.find("model[@name='barreira_1']")
        centro = [float(v) for v in barreira.findtext("pose").split()[:2]]
        disco = barreira.find(".//visual[@name='disco_A_visual']")
        local = [float(v) for v in disco.findtext("pose").split()[:2]]
        self.assertLess(centro[0] + local[0], centro[0])
        self.assertLess(PONTOS_ZONAS["S"][0], centro[0] + local[0])

    def test_paineis_sorteados_reproduzem_a_semente(self):
        self.assertEqual(paineis(2027, 5), paineis(2027, 5))
        self.assertNotEqual(paineis(2027, 5), paineis(2028, 5))

    def test_paineis_sem_sobreposicao_e_com_folga_navegavel(self):
        internas = fronteiras_internas()
        for semente in (1, 7, 2027, 999983):
            with self.subTest(semente=semente):
                escolhidos = paineis(semente, 5)
                self.assertEqual(len(escolhidos), 5)
                for painel in escolhidos:
                    self.assertIn(painel.zonas, [f.zonas for f in internas])
                    folga = 0 if painel.gabarito else FOLGA_LATERAL
                    for ponta in (painel.inicio, painel.fim):
                        self.assertGreaterEqual(math.dist(painel.centro, ponta),
                                                LARGURA_PAINEL / 2 + folga - 1e-9)
                for i, a in enumerate(escolhidos):
                    for b in escolhidos[i + 1:]:
                        distancia = _distancia_ao_segmento(a.centro, *_segmento_do_painel(b))
                        self.assertGreater(distancia, LARGURA_PAINEL / 2)

    def test_arena_colorida_sem_barreiras(self):
        mundo, drone = self.preparar_m2(0)
        self.assertEqual(mundo.attrib["name"], "mundo_m2_sem_barreiras")
        self.assertFalse(any(m.attrib["name"].startswith("barreira_") for m in mundo.findall("model")))
        # Os ultrassons existem mesmo sem painéis; o desvio apenas não é acionado.
        self.assertIsNotNone(drone.find("link[@name='base_link']/sensor[@name='ultrassom_frente']"))
        cores = set()
        for zona, vertices in ZONAS.items():
            piso = mundo.find(f".//visual[@name='piso_{zona}']")
            cores.add(piso.findtext("material/diffuse"))
            arquivo = Path(piso.findtext("geometry/mesh/uri"))
            pontos = [tuple(map(float, linha.split()[1:3])) for linha in arquivo.read_text().splitlines()
                      if linha.startswith("vertex ")]
            for (centro, a, b), borda in zip(zip(pontos[::3], pontos[1::3], pontos[2::3]),
                                            pairwise(vertices + vertices[:1]), strict=True):
                self.assertEqual(centro, PONTOS_ZONAS[zona])
                self.assertEqual((a, b), borda)
                self.assertGreater((b[0] - a[0]) * (centro[1] - a[1]) - (b[1] - a[1]) * (centro[0] - a[0]), 0)
        self.assertEqual(len(cores), len(ZONAS))

    def test_ultrassons_simulados_e_tf_luna_so_na_altura(self):
        _, drone = self.preparar_m2(5)
        base = drone.find("link[@name='base_link']")
        esperados = {"frente": "0", "esquerda": "1.5707963267948966",
                     "direita": "-1.5707963267948966"}
        for nome, yaw in esperados.items():
            sensor = base.find(f"sensor[@name='ultrassom_{nome}']")
            self.assertEqual(sensor.attrib["type"], "gpu_lidar")
            self.assertEqual(sensor.findtext("topic"), f"/s500/ultrassom/{nome}")
            pose = sensor.findtext("pose").split()
            self.assertAlmostEqual(float(pose[5]), float(yaw))
            self.assertGreater(float(sensor.findtext("lidar/range/max")), 2)
        tf_luna = base.find("sensor[@name='tf_luna']")
        self.assertEqual(tf_luna.findtext("topic"), "/s500/infravermelho/scan")
        pose = [float(v) for v in tf_luna.findtext("pose").split()]
        self.assertAlmostEqual(pose[4], math.pi / 2)
        self.assertLess(pose[2], 0)

    def test_leitura_ultrassom_distingue_zona_cega_de_sem_retorno(self):
        class Mensagem:
            range_min, range_max, ranges = .12, 4.0, []

        mensagem = Mensagem()
        self.assertIsNone(leitura_ultrassom(mensagem))
        mensagem.ranges = [float("inf")] * 9
        self.assertIsNone(leitura_ultrassom(mensagem))
        mensagem.ranges = [float("inf")] * 8 + [1.34]
        self.assertEqual(leitura_ultrassom(mensagem), 1.34)
        mensagem.ranges = [float("inf")] * 8 + [.05]
        self.assertEqual(leitura_ultrassom(mensagem), 0.0)

    def test_desvio_contorna_o_gabarito_no_trecho_sc(self):
        resultado = simular_voo(SEMENTE_DEMONSTRACAO, "R7")
        self.assertEqual(resultado["zonas"], "SCDG")
        self.assertGreater(resultado["folga"], .05)

    def test_desvio_aborta_quando_nao_ha_folga_nas_duas_zonas(self):
        controle = DesvioReativo(lambda x, y: False)
        with self.assertRaisesRegex(RuntimeError, "sem folga"):
            controle.avaliar((2, 9), (3, 9), {"frente": .8, "esquerda": None,
                                             "direita": None})

    def test_desvio_prefere_lateral_sem_eco(self):
        controle = DesvioReativo(lambda x, y: True)
        ponto = controle.avaliar((2, 9), (8, 9), {"frente": 1.5, "esquerda": .4,
                                                 "direita": None})
        self.assertLess(ponto[1], 9)

    def test_detecta_segundo_obstaculo_durante_transposicao(self):
        controle = DesvioReativo(lambda x, y: True)
        alvo = (12, 9)
        primeiro_passo = controle.avaliar((2, 9), alvo, {"frente": 1.5})
        margem = controle.avaliar(primeiro_passo, alvo, {"frente": None})
        transposicao = controle.avaliar(margem, alvo, {"frente": None})
        controle.drenar_eventos()
        novo = controle.avaliar(margem, alvo, {"frente": 1.0})
        self.assertNotEqual(novo, transposicao)
        self.assertEqual(controle.drenar_eventos()[0]["evento"], "inicio")

    def test_declaracao_nivel_1_aparece_antes_do_voo(self):
        with patch("builtins.print") as saida:
            self.assertEqual(voar(["--rota", "R7", "--semente", "2027"]), 0)
        texto = " ".join(str(chamada.args[0]) for chamada in saida.call_args_list)
        self.assertIn("Declaração antes da decolagem", texto)
        self.assertIn("Nível 1", texto)
        self.assertIn("R7", texto)

    def test_grade_e_numeracao_usam_os_eixos_da_arena(self):
        mundo, _ = self.preparar_m2(0)
        self.assertEqual(mundo.findtext("scene/grid"), "false")
        grade = mundo.find("model[@name='grade_m2']/link")
        self.assertIsNone(grade.find("collision"))
        for i in range(1, LADO_ARENA):
            for eixo, centro in (("x", (i, LADO_ARENA / 2)), ("y", (LADO_ARENA / 2, i))):
                linha = grade.find(f"visual[@name='grade_{eixo}_{i}_visual']")
                self.assertEqual(tuple(map(float, linha.findtext("pose").split()[:2])), centro)
                self.assertEqual(float(linha.findtext("geometry/box/size").split()[0]), LADO_ARENA)
        self.assertIsNotNone(grade.find("visual[@name='numero_x_18_1_0_0_visual']"))
        self.assertIsNotNone(grade.find("visual[@name='numero_y_18_1_0_0_visual']"))

    def test_trajetorias_retas_cruzam_apenas_as_zonas_previstas(self):
        for rota, (sequencia, _) in ROTAS.items():
            with self.subTest(rota=rota):
                visitadas = []
                for (_, (x1, y1)), (_, (x2, y2)) in pairwise(pontos_rota(rota)):
                    for i in range(201):
                        t = i / 200
                        zona = zona_em(x1 + t * (x2 - x1), y1 + t * (y2 - y1), margem=.20)
                        if zona and (not visitadas or visitadas[-1] != zona):
                            visitadas.append(zona)
                self.assertEqual("".join(visitadas), sequencia)

    def test_menu_rejeita_opcao_invalida_e_aceita_rota_ou_cancelamento(self):
        with patch("builtins.print"), patch("builtins.input", side_effect=["x", "9", " 4 "]):
            self.assertEqual(selecionar_rota(), "R4")
        with patch("builtins.print"), patch("builtins.input", return_value="0"):
            self.assertIsNone(selecionar_rota())

    def test_alvo_ned_usa_a_origem_s_e_inverte_y(self):
        origem = SimpleNamespace(x=20, y=-10)
        self.assertEqual(alvo_ned(origem, (6, 3), -2), (25, -4, -2))
        self.assertEqual(alvo_ned(origem, (16, 9), -2), (35, -10, -2))

    def test_zonas_cobrem_area_de_18_por_18(self):
        area = sum(abs(sum(x1 * y2 - y1 * x2 for (x1, y1), (x2, y2) in
                           pairwise(vertices + vertices[:1]))) / 2 for vertices in ZONAS.values())
        self.assertEqual(area, 18 * 18)

    def test_exemplo_tabela_3_nivel_2(self):
        for percurso, esperado in (("SA", 12.55), ("SAC", 45.10), ("SACD", 97.65), ("SACDG", 150)):
            with self.subTest(percurso=percurso):
                pontos = pontuar("R2", percurso, 50, 2.5, GABARITO_TREINO)
                self.assertAlmostEqual(pontos, esperado, places=2)

    def test_nivel_1_e_limites(self):
        self.assertEqual(pontuar("R1", ROTAS["R1"][0], 60, 3), 100)
        self.assertEqual(pontuar("R1", "SBEG", 50, 3), 0)
        self.assertEqual(pontuar("R1", "SADG", 50, 3.001), 0)
        self.assertEqual(pontuar("R1", "SADG", 300, 2), 0)
        self.assertAlmostEqual(pontuar("R1", "SADG", 120, 2), 85)

    def test_gabarito_valida_zonas_e_valores(self):
        self.assertEqual(ler_gabarito("A=40,B=-20,C=40,D=20,E=-20"), GABARITO_TREINO)
        for texto in ("A=40", "A=20,A=40,B=-20,C=40,D=20,E=-20", "A=10,B=-20,C=40,D=20,E=-20"):
            with self.subTest(texto=texto), self.assertRaises(ValueError):
                ler_gabarito(texto)

    def test_nomes_dos_elementos_do_trem_de_pouso_sao_distintos(self):
        _, _, drone = montar_mundo()
        base = drone.find("link[@name='base_link']")
        nomes = [item.attrib["name"] for item in base if "name" in item.attrib]
        self.assertCountEqual(nomes, set(nomes))


if __name__ == "__main__":
    unittest.main(verbosity=2)
