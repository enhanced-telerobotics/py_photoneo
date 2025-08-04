#!/usr/bin/env python3
"""
MotionCam class for Photoneo 3D cameras.

This class provides a high-level interface for capturing color frames and point clouds
from Photoneo MotionCam devices using the Harvesters framework.
"""

import numpy as np
import open3d as o3d
from typing import Optional, List, Tuple
from genicam.genapi import NodeMap
from harvesters.core import Component2DImage, Harvester, ImageAcquirer
import logging

from utils.gentl_producer_loader import producer_path
from utils.utils import data_stream_reset


class MotionCam:
    """
    A high-level interface for Photoneo MotionCam 3D cameras.
    
    This class provides convenient methods to capture color frames and point clouds
    from MotionCam devices.
    """

    def __init__(self, device_serial: str):
        """
        Initialize the MotionCam instance.
        
        Args:
            device_serial (str): The serial number of the device to connect to.
        """
        self.device_serial = device_serial
        self.harvester: Optional[Harvester] = None
        self.ia: Optional[ImageAcquirer] = None
        self.features: Optional[NodeMap] = None
        self._is_connected = False

    def connect(self) -> bool:
        """
        Connect to the MotionCam device.
        
        Returns:
            bool: True if connection successful, False otherwise.
        """
        try:
            self.harvester = Harvester()
            self.harvester.add_file(
                str(producer_path), check_existence=True, check_validity=True)
            self.harvester.update()

            logging.info(f"Connecting to device: {self.device_serial}")
            self.ia = self.harvester.create(
                {"serial_number": self.device_serial})
            self.features = self.ia.remote_device.node_map

            logging.info(
                f"Device Firmware version: {self.features.DeviceFirmwareVersion.value}")

            # Check if this is a MotionCam device
            if hasattr(self.features, 'IsMotionCam3D_Val') and not self.features.IsMotionCam3D_Val.value:
                logging.warning(
                    "Device may not be a MotionCam3D - some features may not be available")

            # Load default settings
            self.features.UserSetSelector.value = "Default"
            self.features.UserSetLoad.execute()

            self._is_connected = True
            logging.info("Successfully connected to MotionCam device")
            return True

        except Exception as e:
            logging.error(
                f"Failed to connect to device {self.device_serial}: {e}")
            self.disconnect()
            return False

    def disconnect(self):
        """Disconnect from the MotionCam device and clean up resources."""
        try:
            if self.ia:
                if self.ia.is_acquiring():
                    self.ia.stop()
                self.ia.destroy()
                self.ia = None

            if self.harvester:
                self.harvester.reset()
                self.harvester = None

            self.features = None
            self._is_connected = False
            logging.info("Disconnected from MotionCam device")

        except Exception as e:
            logging.error(f"Error during disconnect: {e}")

    def _setup_software_trigger(self):
        """Configure the device for software trigger mode."""
        if not self._is_connected or not self.features:
            raise RuntimeError("Device not connected")

        self.features.TriggerSelector.value = "FrameStart"
        self.features.TriggerMode.value = "On"
        self.features.TriggerSource.value = "Software"

    def _enable_components(self, component_list: List[str]):
        """Enable specified components for data capture."""
        if not self._is_connected or not self.features:
            raise RuntimeError("Device not connected")

        for component in self.features.ComponentSelector.symbolics:
            self.features.ComponentSelector.value = component
            self.features.ComponentEnable.value = component in component_list

        if component_list:
            self.features.ComponentSelector.value = component_list[-1]

    def get_frame(self, include_colors: bool = False) -> Optional[dict]:
        """
        Capture a complete frame from the MotionCam with specified components.
        
        Args:
            include_colors (bool): Whether to include color/intensity information.
        
        Returns:
            buffer: The complete frame buffer containing all components, or None if capture failed.
        """
        if not self._is_connected:
            logging.error("Device not connected. Call connect() first.")
            return None

        try:
            # Configure for capture
            self._setup_software_trigger()

            if include_colors and hasattr(self.features, 'IsMotionCam3D_Val') and self.features.IsMotionCam3D_Val.value:
                # Enable both range and intensity for colored capture
                self._enable_components(["Range", "Intensity"])
                self.features.CameraSpace.value = "ColorCamera"
                self.features.CameraTextureSource.value = "Color"
                self.features.Scan3dOutputMode.value = "CalibratedABC_Grid"
            elif include_colors:
                # For color-only capture or devices without motion cam
                self._enable_components(["Intensity"])
                if hasattr(self.features, 'CameraSpace'):
                    self.features.CameraSpace.value = "ColorCamera"
                if hasattr(self.features, 'CameraTextureSource'):
                    self.features.CameraTextureSource.value = "Color"
            else:
                # Enable only range data
                self._enable_components(["Range"])
                self.features.Scan3dOutputMode.value = "CalibratedABC_Grid"

            # Prepare for acquisition
            data_stream_reset(self.ia)
            self.ia.start()

            # Trigger and capture
            self.features.TriggerSoftware.execute()

            buffer = self.ia.fetch(timeout=10)
            if not buffer.payload.components:
                logging.error("No components received in buffer")
                buffer.queue()  # Return buffer to queue
                return None

            logging.info(
                f"Captured frame with {len(buffer.payload.components)} component(s)")
            return {component.data_format: component for component in buffer.payload.components}

        except Exception as e:
            logging.error(f"Failed to capture frame: {e}")
            return None
        finally:
            if self.ia and self.ia.is_acquiring():
                self.ia.stop()

    def get_color_frame(self, frame_buffer: dict) -> Optional[np.ndarray]:
        """
        Extract color frame from a captured frame buffer.
        
        Args:
            frame_buffer: Frame buffer to extract color from.
        
        Returns:
            np.ndarray: Color frame as numpy array in RGB format, or None if extraction failed.
                       Shape depends on the camera resolution and color format.
        """
        try:
            # Find color component
            color_component = frame_buffer.get('RGB8', None)

            if color_component is None:
                logging.error("No color component found in frame buffer")
                return None

            # Convert to appropriate numpy array format
            color_data = color_component.data.copy()

            # Reshape based on data format
            if color_component.data_format == "RGB8":
                # RGB8 format - reshape to (height, width, 3)
                color_frame = color_data.reshape(
                    color_component.height, color_component.width, 3)
            else:
                logging.warning(
                    f"Unknown color format: {color_component.data_format}")
                color_frame = color_data

            logging.info(
                f"Extracted color frame: {color_frame.shape}, format: {color_component.data_format}")
            return color_frame

        except Exception as e:
            logging.error(f"Failed to extract color frame: {e}")
            return None

    def get_point_cloud(self, frame_buffer: dict) -> Optional[np.ndarray]:
        """
        Extract point cloud from a captured frame buffer.
        
        Args:
            frame_buffer: Frame buffer to extract point cloud from.
        
        Returns:
            np.ndarray: Point cloud as numpy array of shape (N, 3) where N is the number of points,
        """
        try:
            # Find range components
            range_component = frame_buffer.get('Coord3D_ABC32f', None)

            if range_component is None:
                logging.error("No range component found in frame buffer")
                return None

            # Extract 3D points
            range_data = range_component.data.copy()

            # Handle different data shapes
            if len(range_data.shape) == 3:
                # Already in (height, width, 3) format
                points_3d = range_data
            elif len(range_data.shape) == 1:
                # Flat array, reshape to 3D points
                if range_data.size % 3 != 0:
                    logging.error(
                        f"Range data size {range_data.size} is not divisible by 3")
                    return None
                H = range_component.height
                W = range_component.width
                points_3d = range_data.reshape(H, W, 3).astype(np.float64)
            else:
                logging.error(
                    f"Unexpected range data shape: {range_data.shape}")
                return None

            logging.info(f"Extracted point cloud with {len(points_3d)} points")
            return points_3d

        except Exception as e:
            logging.error(f"Failed to extract point cloud: {e}")
            return None

    def __enter__(self):
        """Context manager entry."""
        if not self.connect():
            raise RuntimeError(
                f"Failed to connect to device {self.device_serial}")
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.disconnect()


# Example usage
if __name__ == "__main__":
    pass
