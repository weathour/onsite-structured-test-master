import pandas as pd
from pyproj import Proj

file_path = 'location_20250109181136.csv'
data = pd.read_csv(file_path)

latitudeTemp = data['field.latitude']
longitudeTemp = data['field.longitude']
yawTemp = data['field.yaw']

lonlat2xy = Proj(proj='utm',zone=49,ellps='WGS84', preserve_units='m')
ego_x, ego_y = lonlat2xy(longitudeTemp, latitudeTemp, inverse=False)

data_path = []
for i in range(len(ego_x)):
    dataTemp = [ego_x[i], ego_y[i], yawTemp[i], 15]
    data_path.append(dataTemp)
# print(data_path)

step = 100
downsampled_data = [data_path[i] for i in range(0, len(data_path), step)]
downsampled_data.append(data_path[len(data_path) - 1])
print(downsampled_data)
