from streamlit.testing.v1 import AppTest


def test_partial_layout_warns():
    ui = AppTest.from_file("../app/router_app.py", default_timeout=60).run()
    assert not ui.exception and ui.metric[0].value == "3 / 3"
    ui.checkbox[1].check().run()
    assert not ui.exception and ui.error and ui.metric[0].value == "1 / 3"
    assert "Incomplete" in ui.error[0].value
