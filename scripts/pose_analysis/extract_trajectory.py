from pose_analyzer import PoseAnalyzer

def main():
    log_dir = "/home/maxi/team23_i2ros_2025/car_logs/pose"
    analyzer = PoseAnalyzer(log_dir)
    # Nur diese Datei laden, deshalb explizites Muster
    if analyzer.load_logs(pattern="pose_log_20250712_005256.csv"):
        print("Log geladen!")
        # z.B. Daten exportieren
        output_file = analyzer.export_position_data("exported_trajectory.csv", downsample=10)
        print(f"Positionen exportiert nach {output_file}")
    else:
        print("Fehler beim Laden der Datei!")

if __name__ == "__main__":
    main()
