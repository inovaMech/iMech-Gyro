import xacro

doc = xacro.process_file('gyro.xacro')

with open('gyro.urdf', 'w', encoding='utf-8') as f:
    f.write(doc.toprettyxml(indent='    '))

print("Arquivo gyro.urdf gerado com sucesso em UTF-8!")
