const DEFAULT_CLOUD_RUN_URL = 'https://YOUR-CLOUD-RUN-URL';

function getCloudRunUrl() {
  return (
    PropertiesService.getScriptProperties().getProperty('CLOUD_RUN_URL') ||
    DEFAULT_CLOUD_RUN_URL
  ).replace(/\/+$/, '');
}

function doGet() {
  return HtmlService.createHtmlOutputFromFile('Nav')
    .setTitle('A* 길찾기 대시보드 시뮬레이터')
    .setXFrameOptionsMode(HtmlService.XFrameOptionsMode.ALLOWALL);
}

function solveAStar(payload) {
  const baseUrl = getCloudRunUrl();
  if (!baseUrl || baseUrl.indexOf('YOUR-CLOUD-RUN-URL') !== -1) {
    throw new Error('CLOUD_RUN_URL을 설정하세요 (Code.gs 또는 스크립트 속성).');
  }

  try {
    const res = UrlFetchApp.fetch(baseUrl + '/astar', {
      method: 'post',
      contentType: 'application/json',
      payload: JSON.stringify(payload || {}),
      muteHttpExceptions: true,
    });
    const code = res.getResponseCode();
    const text = res.getContentText();
    if (code < 200 || code >= 300) {
      throw new Error('API 오류 (' + code + '): ' + text);
    }
    return JSON.parse(text);
  } catch (err) {
    throw new Error('Cloud Run 호출 실패: ' + err.message);
  }
}
