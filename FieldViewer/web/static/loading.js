// Shows what the Electron app is doing (status) or why the backend didn't start (error).
const params = new URLSearchParams(location.search);
const status = params.get('status');
if (status) document.getElementById('status').textContent = status;
const error = params.get('error');
if (error) {
  document.getElementById('status').textContent = "Couldn't start the simulator";
  document.getElementById('spinner').hidden = true;
  const pre = document.getElementById('error');
  pre.textContent = error + '\n\nTry running ./gradlew :FieldViewer:run in the repo to see the full error.';
  pre.hidden = false;
}
