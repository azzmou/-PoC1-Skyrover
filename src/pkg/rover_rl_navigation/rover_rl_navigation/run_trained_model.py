import os
from rover_env import RoverEnv
from stable_baselines3 import PPO

def main():
    model_path = os.path.join("models", "ppo_rover_model.zip")
    if not os.path.exists(model_path):
        raise FileNotFoundError(f"Modello non trovato: {model_path}")

    env = RoverEnv(goal=(2.0, 2.0))
    model = PPO.load(model_path, env=env)

    try:
        obs, _ = env.reset()
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            if terminated or truncated:
                print("Episodio terminato. Reset in corso...")
                obs, _ = env.reset()
    except KeyboardInterrupt:
        print("Interrotto.")
    finally:
        env.close()

if __name__ == '__main__':
    main()