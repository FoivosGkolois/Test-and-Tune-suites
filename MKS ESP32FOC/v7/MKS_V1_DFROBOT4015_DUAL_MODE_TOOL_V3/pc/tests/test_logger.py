from pc.session_logger import SessionLogger

def test_logger(tmp_path):
    logger = SessionLogger(tmp_path)
    folder = logger.start_test({"test_type":"VOLTAGE_TIMED"})
    logger.write_sample({"mode":"VOLTAGE","command_unit":"V","command_applied_user":0.5})
    assert logger.finish_test({"result":"COMPLETE"}) == folder
    assert (folder/"telemetry.csv").exists()
