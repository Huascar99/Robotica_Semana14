from flask import Flask, jsonify, render_template, request
from compilador_spike import compilar_y_ejecutar_spike_v3
from motor_robot import ejecutar_simulacion

app = Flask(__name__)


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/ejecutar", methods=["POST"])
def ejecutar():
    datos = request.get_json(silent=True) or {}
    codigo = datos.get("codigo", "")
    modo = datos.get("modo", "clasico")
    if not isinstance(codigo, str):
        codigo = str(codigo)
    if modo == "spike_v3":
        return jsonify(compilar_y_ejecutar_spike_v3(codigo))
    return jsonify(ejecutar_simulacion(codigo))


@app.route("/compilar_spike", methods=["POST"])
def compilar_spike():
    datos = request.get_json(silent=True) or {}
    codigo = datos.get("codigo", "")
    if not isinstance(codigo, str):
        codigo = str(codigo)
    resultado = compilar_y_ejecutar_spike_v3(codigo)
    return jsonify(resultado)


if __name__ == "__main__":
    app.run(debug=True, host="127.0.0.1", port=5000)
