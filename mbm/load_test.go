package mbm

import (
	"slices"
	"testing"
)

func TestPandaModel(t *testing.T) {
	model, err := pandaModel()
	if err != nil {
		t.Fatal(err)
	}
	if got := len(model.DoF()); got != 7 {
		t.Fatalf("DoF = %d, want 7", got)
	}
	gif, err := model.Geometries(make([]float64, 7))
	if err != nil {
		t.Fatal(err)
	}
	var labels []string
	for _, g := range gif.Geometries() {
		labels = append(labels, g.Label())
	}
	// Allowed-collision pairs from MBM name links; they must match rdk's geometry labels.
	for _, link := range []string{"panda_link0", "panda_link7", "panda_hand", "panda_leftfinger"} {
		if !slices.Contains(labels, geometryLabel(link)) {
			t.Errorf("no geometry labelled %q; labels: %v", geometryLabel(link), labels)
		}
	}
}
