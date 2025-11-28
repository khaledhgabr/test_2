#!/usr/bin/env python3
"""
Visualize wheel tracks from the WheelTracksPlugin PNG output.
Displays real-time track texture updates as the robot moves.
"""

import os
import time
import cv2
import numpy as np
from pathlib import Path


def visualize_tracks():
    """Display wheel tracks PNG file with updates"""

    png_path = "/tmp/wheel_tracks_debug.png"

    print("=" * 60)
    print("Wheel Tracks Visualization")
    print("=" * 60)
    print(f"\nMonitoring track file: {png_path}")
    print("Press 'q' to quit")
    print("\nStarting display... (may take a few seconds to load)")
    print("-" * 60)

    last_mtime = 0
    update_count = 0

    try:
        while True:
            if os.path.exists(png_path):
                current_mtime = os.path.getmtime(png_path)

                # File was updated
                if current_mtime != last_mtime:
                    try:
                        img = cv2.imread(png_path, cv2.IMREAD_GRAYSCALE)

                        if img is not None:
                            update_count += 1
                            height, width = img.shape

                            # Create colored visualization
                            # Convert to 3-channel for colorization
                            img_color = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

                            # Apply colormap to show depth (white=no tracks, darker=deeper tracks)
                            img_color = cv2.applyColorMap(255 - img, cv2.COLORMAP_TURBO)

                            # Add info text
                            font = cv2.FONT_HERSHEY_SIMPLEX
                            font_scale = 0.6
                            color = (255, 255, 255)  # White text
                            thickness = 1

                            # Background for text
                            cv2.rectangle(img_color, (5, 5), (300, 80), (0, 0, 0), -1)

                            cv2.putText(img_color, f"Update: {update_count}",
                                      (10, 30), font, font_scale, color, thickness)
                            cv2.putText(img_color, f"Size: {width}x{height} px",
                                      (10, 55), font, font_scale, color, thickness)

                            # Resize for better viewing if too large
                            display_height = 600
                            if height > display_height:
                                scale = display_height / height
                                new_height = display_height
                                new_width = int(width * scale)
                                img_color = cv2.resize(img_color, (new_width, new_height))

                            cv2.imshow('Wheel Tracks', img_color)

                            print(f"\r[Update #{update_count}] Track texture updated - "
                                  f"Size: {width}x{height}px", end='', flush=True)

                            last_mtime = current_mtime

                    except Exception as e:
                        print(f"Error reading image: {e}")

                # Check for key press
                key = cv2.waitKey(100) & 0xFF
                if key == ord('q'):
                    print("\n" + "-" * 60)
                    print("Quitting visualization...")
                    break

            else:
                print(f"\rWaiting for track file... ({png_path})", end='', flush=True)
                time.sleep(1)

    except KeyboardInterrupt:
        print("\n" + "-" * 60)
        print("Interrupted by user")

    finally:
        cv2.destroyAllWindows()
        print(f"\nVisualization complete - Total updates: {update_count}")
        print("=" * 60)


def analyze_tracks():
    """Analyze track texture statistics"""

    png_path = "/tmp/wheel_tracks_debug.png"

    if not os.path.exists(png_path):
        print(f"Track file not found: {png_path}")
        return

    img = cv2.imread(png_path, cv2.IMREAD_GRAYSCALE)

    if img is None:
        print(f"Could not read image: {png_path}")
        return

    # Statistics
    height, width = img.shape
    total_pixels = height * width
    white_pixels = np.sum(img == 255)
    black_pixels = np.sum(img == 0)
    track_pixels = total_pixels - white_pixels
    track_coverage = (track_pixels / total_pixels) * 100

    print("\nTrack Texture Analysis")
    print("=" * 60)
    print(f"Resolution: {width} x {height} pixels")
    print(f"Total pixels: {total_pixels:,}")
    print(f"White (no tracks): {white_pixels:,} ({100*white_pixels/total_pixels:.2f}%)")
    print(f"Track pixels: {track_pixels:,} ({track_coverage:.2f}%)")
    print(f"Black (deepest): {black_pixels:,}")
    print(f"Mean intensity: {np.mean(img):.1f}")
    print(f"Min intensity: {np.min(img)}")
    print(f"Max intensity: {np.max(img)}")
    print("=" * 60)


if __name__ == "__main__":
    import sys

    if len(sys.argv) > 1 and sys.argv[1] == "--analyze":
        analyze_tracks()
    else:
        try:
            visualize_tracks()
        except ImportError:
            print("Error: opencv-python (cv2) not installed")
            print("Install with: pip install opencv-python")
            analyze_tracks()
