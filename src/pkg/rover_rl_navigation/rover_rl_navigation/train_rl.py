import os
import signal
import sys
from rover_env import RoverEnv
from stable_baselines3 import PPO

def main():
    # Crea cartella modelli
    os.makedirs("models", exist_ok=True)
    
    env = RoverEnv(goal=(2.0, 2.0), max_steps=1000)  # aumentato max_steps

    # Gestore per salvare con Ctrl+C
    def signal_handler(sig, frame):
        print("\n🛑 Salvataggio modello in corso...")
        model.save("models/ppo_rover_model")
        env.close()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    try:
        model = PPO('MlpPolicy', env, verbose=1, device='cpu')
        model.learn(total_timesteps=200_000)  # aumentato timestep
        model.save("models/ppo_rover_model")
        print("✅ Training completato e modello salvato.")
    finally:
        env.close()

if __name__ == '__main__':
    main()