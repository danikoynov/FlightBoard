import busio

class IMU9250:
    """
    A class that contains the necessary methods
    to communicate with the IMU (Internal Measurement Unit)
    and to extract the readings from the sensors.
    """
    
    GYRO_CONFIG = 0x1B    # Register where the gyro config resides
    ACCEL_CONFIG = 0x1C   # Register where the acceleration config resides 
    MPU_ADDRESS = 0x68    # The address of the MPU on the bus
    PWR_MGMT_1 = 0x6B     # Power management register
    ACC_ADD_BEG = 0x3B    # Register address where acceleration measurements begin 
    TEMP_ADD_BEG = 0x41   # Register address where temperatue measurements begin
    GYRO_ADD_BEG = 0x43   # Register address where gyro measurements begin
    
    def __init__(self, i2c: busio.I2C):
        """
        Initializes the IMU class by assigning the i2c protocol.
        """
        
        self.i2c = i2c
        self.write_to_register(self.PWR_MGMT_1, 0x00) # Wake up the chip
        self.acc_sensitivity = self.get_acceleration_sensitivity()
        self.gyro_sensitivity = self.get_gyroscope_sensitivity()
        
        print("IMU initialized")
        print(f"Acceleration sensitivity: {self.acc_sensitivity}")
        print(f"Gyroscope sensitivity: {self.gyro_sensitivity}")
        
    def get_acceleration_sensitivity(self):
        """
        Returns the acceleration sensitivity from the IMU configs.
        """
        config = (self.read_register(self.ACCEL_CONFIG, 1))[0]
        
        afs_sel = (config >> 3) & 0b11
        
        if afs_sel == 0:
            sensitivity = 16384
        elif afs_sel == 1:
            sensitivity = 8192
        elif afs_sel == 2:
            sensitivity = 4096
        else:
            sensitivity = 2048
            
        return sensitivity
    
    def get_gyroscope_sensitivity(self):
        """
        Returns the gyroscope sensitivity from the IMU configs.
        """
        config = (self.read_register(self.GYRO_CONFIG, 1))[0]
        
        fs_sel = (config >> 3) & 0b11
        
        if fs_sel == 0:
            sensitivity = 131.0
        elif fs_sel == 1:
            sensitivity = 65.5
        elif fs_sel == 2:
            sensitivity = 32.8
        else:
            sensitivity = 16.4
            
        return sensitivity
    
    def write_to_register(self, reg: int, value: int):
        """
        Writes the given value to the register of the IMU.
        
        Parameters
        ----------
        reg: int
            The register to be written to.
        value: int
            The value to be written in the register.
        """
        
        while not self.i2c.try_lock():
            pass
        
        try:
            self.i2c.writeto(self.MPU_ADDRESS, bytes([reg, value]))
        finally:
            self.i2c.unlock()
    
    def read_register(self, start_reg: int, count):
        """
        Reads a byte seqeunce from the IMU.
        
        Parameters
        ----------
        start_reg: int
            The register from which we start reading bytes.
        count: int
            The number of bytes to be read.
        
        Returns
        -------
        buf: bytearray
            A list containing the bytes read during communication.
        """
        
        buf = bytearray(count)
        while not self.i2c.try_lock():
            pass
        
        try: self.i2c.writeto_then_readfrom(
            self.MPU_ADDRESS,
            bytes([start_reg]),
            buf
        )
        
        finally:
            self.i2c.unlock()
            
        return buf
    
    @staticmethod
    def bytes_to_int(msb: int, lsb: int):
        """
        Given the most significant byte (msb)
        and the least significant byte (lsb) of a
        two-byte (signed) number returns the number.
        
        The conversion uses the two-complement 
        representation of numbers.
        
        Parameters
        ----------
        msb: int
            Most significant byte.
        lsb: int
            Least significant byte.
        """
        
        value = (msb << 8) | lsb # Concatenate the msb with the lsb
        
        if value & (1 << 15): # The most significant bit is non-zero,
            value -= (1 << 16) # thus the number is negative
            
        return value
    
    def get_acceleration(self):
        """
        Returns a vector containing the acceleration vector
        in a reference frame attached to the IMU.
        """
        
        data = self.read_register(self.ACC_ADD_BEG, 6)
        ax_raw = self.bytes_to_int(data[0], data[1])
        ay_raw = self.bytes_to_int(data[2], data[3])
        az_raw = self.bytes_to_int(data[4], data[5])
        
        ax = ax_raw / self.acc_sensitivity
        ay = ay_raw / self.acc_sensitivity
        az = az_raw / self.acc_sensitivity

        return (ax, ay, az)

    def get_temperature(self):
        """
        Returns the temperature measured by the IMU in degrees Celsius.
        """
        
        data = self.read_register(self.TEMP_ADD_BEG, 2)
        temp_raw = self.bytes_to_int(data[0], data[1])
        
        temp_c = (temp_raw / 333.87) + 21.0
        
        return temp_c
    
    def get_gyroscope(self):
        """
        Returns the angular velocity vector (gx, gy, gz)
        in the IMU reference frame.
        The values are returned in degrees per second.
        """
        
        data = self.read_register(self.GYRO_ADD_BEG, 6)
        gx_raw = self.bytes_to_int(data[0], data[1])
        gy_raw = self.bytes_to_int(data[2], data[3])
        gz_raw = self.bytes_to_int(data[4], data[5])
        
        gx = gx_raw / self.gyro_sensitivity
        gy = gy_raw / self.gyro_sensitivity
        gz = gz_raw / self.gyro_sensitivity
        
        return (gx, gy, gz)

    