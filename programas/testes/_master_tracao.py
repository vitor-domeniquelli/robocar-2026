"""Tracao MASTER: degrau ESC +2 do TesteMotores, CC315417/418."""
from Controle_BT_teste import VehicleController,TRACTION_CHANNEL,TRACTION_FORWARD_US,PWM_FREQUENCY_HZ

DEGRAU_MASTER = 2
CONTAGEM_FRENTE_MASTER = 328
PULSO_FRENTE_MASTER_US = CONTAGEM_FRENTE_MASTER * 1_000_000 / (PWM_FREQUENCY_HZ * 4096)

class ControladorMaster(VehicleController):
    """Preserva armamento/watchdog/neutro; exclusivo MASTER nesta entrega."""
    def _write_traction(self,pulse_us):
        if pulse_us == TRACTION_FORWARD_US:
            # Contagem exata, como TesteMotores; nao arredondar por us.
            self.pca.channels[TRACTION_CHANNEL].duty_cycle = CONTAGEM_FRENTE_MASTER << 4
            self.traction_us = PULSO_FRENTE_MASTER_US
        else:
            # Neutro/re e rejeicao de pulsos desconhecidos continuam iguais.
            super()._write_traction(pulse_us)
